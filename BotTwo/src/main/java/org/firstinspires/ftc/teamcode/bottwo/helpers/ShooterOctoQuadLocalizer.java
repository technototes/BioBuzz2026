package org.firstinspires.ftc.teamcode.bottwo.helpers;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.OctoQuadConfig;
import com.pedropathing.revhub.localizers.OctoQuadLocalizer;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuadImpl;
import com.qualcomm.hardware.lynx.LynxI2cDeviceSynch;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

// Pedro's OctoQuad localizer, plus the flywheel encoder. Pedro only reads the robot's position, so
// this reads the position AND the encoders together, to get the flywheel speed without another read.
@Configurable
public class ShooterOctoQuadLocalizer extends OctoQuadLocalizer {

    public static int FLYWHEEL_PORT = 3; // counting from 0
    public static int FLYWHEEL_SAMPLE_MS = 50; // longer = smoother but slower to react

    // AI: After a failed read, ask for the fast I2C speed again. It's normally only set at Init, and after
    // an I2C fault every read got about 5 ms slower until the next Init, as if the hub had gone back to
    // its default slow speed.
    public static boolean RESTORE_LINK_SPEED = true;
    public static double LINK_RESTORE_MS = 100; // wait at least this long between tries
    public static int linkFixes = 0; // times we've done it since Init
    private final ElapsedTime sinceLinkFix = new ElapsedTime();
    private boolean readFailed = false;

    private final DistanceUnit unit;
    private final int sampleMs;
    private final OctoQuad.LocalizerDataBlock position = new OctoQuad.LocalizerDataBlock();
    private final OctoQuad.EncoderDataBlock encoders = new OctoQuad.EncoderDataBlock();
    private final ElapsedTime sinceGoodFlywheelRead = new ElapsedTime();
    private MotionState motion;
    private double flywheelVelocity;
    private int flywheelPosition;
    private long flywheelReadNanos;

    public ShooterOctoQuadLocalizer(HardwareMap h, OctoQuadConfig config) {
        super(h, config);
        unit = config.globalDistanceUnit.get();
        sampleMs = FLYWHEEL_SAMPLE_MS;
        octoQuad.setSingleVelocitySampleInterval(FLYWHEEL_PORT, sampleMs);
        linkFixes = 0;
    }

    @Override
    public void update() {
        if (encoders == null) {
            // Pedro's constructor calls update() before the fields in this class exist
            super.update();
            return;
        }
        restoreLinkSpeed();
        octoQuad.readLocalizerDataAndAllEncoderData(position, encoders);
        if (!encoders.isDataValid() || !position.isDataValid()) {
            readFailed = true;
        }
        if (encoders.isDataValid()) {
            // The OctoQuad reports ticks per sample, so convert to ticks per second. The flywheel only
            // ever spins one way, so ignore the sign: then the encoder direction can't be set wrong.
            flywheelVelocity =
                (Math.abs((double) encoders.velocities[FLYWHEEL_PORT]) * 1000) / sampleMs;
            flywheelPosition = encoders.positions[FLYWHEEL_PORT];
            flywheelReadNanos = System.nanoTime();
            sinceGoodFlywheelRead.reset();
        }
        if (position.isDataValid()) {
            motion = MotionState.ofVelocity(
                new Pose(
                    unit.fromMm(position.posX_mm),
                    unit.fromMm(position.posY_mm),
                    position.heading_rad
                ),
                new Velocity(
                    unit.fromMm(position.velX_mmS),
                    unit.fromMm(position.velY_mmS),
                    position.velHeading_radS
                )
            );
        }
    }

    private void restoreLinkSpeed() {
        if (
            !RESTORE_LINK_SPEED ||
            !readFailed ||
            sinceLinkFix.milliseconds() < LINK_RESTORE_MS ||
            !(octoQuad instanceof OctoQuadImpl)
        ) {
            return;
        }
        Object link = ((OctoQuadImpl) octoQuad).getDeviceClient();
        if (link instanceof LynxI2cDeviceSynch) {
            ((LynxI2cDeviceSynch) link).setBusSpeed(LynxI2cDeviceSynch.BusSpeed.FAST_400K);
            linkFixes++;
        }
        readFailed = false;
        sinceLinkFix.reset();
    }

    @Override
    public void setPose(Pose pose) {
        super.setPose(pose);
        if (motion != null) {
            motion = motion.withPose(pose);
        }
    }

    @Override
    public MotionState state() {
        return motion != null ? motion : super.state();
    }

    // Flywheel speed in ticks per second, never negative
    public double getFlywheelVelocity() {
        return flywheelVelocity;
    }

    // AI: Raw encoder count at the last good read. Unlike the velocity, it isn't averaged over time.
    public int getFlywheelPosition() {
        return flywheelPosition;
    }

    // AI: System.nanoTime() of the last good read
    public long getFlywheelReadNanos() {
        return flywheelReadNanos;
    }

    public double msSinceGoodFlywheelRead() {
        return sinceGoodFlywheelRead.milliseconds();
    }
}
