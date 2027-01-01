package org.firstinspires.ftc.teamcode.bottwo.subsystems;

import static java.lang.Math.clamp;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.technototes.library.command.CommandScheduler;
import com.technototes.library.hardware.motor.EncodedMotor;
import com.technototes.library.hardware.servo.Servo;
import com.technototes.library.logger.Log;
import com.technototes.library.logger.LogConfig;
import com.technototes.library.logger.Loggable;
import com.technototes.library.subsystem.Subsystem;
import com.technototes.library.util.MathUtils;
import com.technototes.library.util.PIDFController;
import org.firstinspires.ftc.teamcode.bottwo.Hardware;
import org.firstinspires.ftc.teamcode.bottwo.Robot;
import org.firstinspires.ftc.teamcode.bottwo.Setup;
import org.firstinspires.ftc.teamcode.bottwo.helpers.LoopTimes;
import org.firstinspires.ftc.teamcode.bottwo.helpers.TurretInterpolator;

/** reformatted with ai functionality appears unchanged
/**
 * Aims the turret and hood at the nearest hive, and spins the launcher flywheel.
 *
 * SOTM = "shoot on the move": aim at a point offset from the hive to cancel out the robot's motion.
 *
 * Units: inches, radians, seconds, encoder ticks/sec for the flywheel, 0-1 for servo positions.
 * Public static fields can be edited live in Panels.
 */
@Configurable
public class TurretSubsystem implements Loggable, Subsystem {

    // ---------- Targets ----------

    private static final Pose HIVE_TARGET1 = new Pose(60, 54);
    private static final Pose HIVE_TARGET2 = new Pose(60, 90);
    // Field y where we switch from HIVE_TARGET1 (below) to HIVE_TARGET2 (at or above)
    public static double TARGET_SWITCH_THRESHOLD = 72;

    // Range of distances we have launcher and hood data for
    private static final double MIN_DISTANCE = 24;
    private static final double MAX_DISTANCE = 75;

    // ---------- Shoot on the move ----------

    // Which parts use SOTM
    public static boolean turretSOTM = true;
    public static boolean velocitySOTM = true;
    public static boolean hoodSOTM = true;
    public static boolean headingSOTM = false;

    // AI: Seconds the ball is in the air: FLIGHT_TIME_BASE + FLIGHT_TIME_PER_INCH * inches to the hive.
    // Timed from 39 balls in the 12/31/26 video, from 24 to 64 inches, to within about 0.05 s.
    public static double FLIGHT_TIME_BASE = 0.42;
    public static double FLIGHT_TIME_PER_INCH = 0.0043;
    public static double ejectiontime = .07; // seconds of acceleration to add to our velocity
    // AI: Seconds to smooth the measured acceleration over. Without it, sensor noise made the target speed
    // jump by up to 185 ticks/sec from one loop to the next. Longer = steadier but later.
    public static double ACCELERATION_SMOOTHING = 0.1;
    public static double TWIST_CONSTANT = 0.1; // seconds of turning to lead by, for headingSOTM

    // Limits on the measured robot velocity, so a bad reading can't throw off the aim
    private static final double MAX_DRIVE_VELOCITY = 100; // in/s
    private static final double MAX_TWIST = 10; // rad/s

    // ---------- Turret servo ----------

    public static double TURRET_CENTER = 0.5; // points straight Forward
    public static double TURRET_MIN = 0.01;
    public static double TURRET_MAX = 0.99;
    // Degrees the turret turns as the servo goes from 0 to 1
    public static double TURRET_RANGE_DEG = 420;

    // ---------- Hood servo ----------

    public static double HOOD_MIN = 0.64; // same as MIN_HOOD in TurretInterpolator
    public static double HOOD_MAX = 1;
    public static double HOOD_INCREMENT = 0.01; // manual adjustment per button press
    // Velocity compensation: hood degrees to add per tick/sec of launcher error (0 = off)
    public static double hoodCompScalar = 0;
    public static double HOOD_POSITION_TO_ANGLE_CONSTANT = 43.42105; // degrees per 1.0 of servo

    // AI: The first ball leaves while the launcher is a little fast and the last one while it's slow, so
    // slide the hood during the burst to make up for it. These get added to the hood position, and by
    // the distance table 0.01 is about 0.4 inches (higher = farther). First ball still long: make
    // HOOD_FIRST_BALL more negative. Last ball still short: make HOOD_LAST_BALL bigger. 0 = off.
    public static double HOOD_FIRST_BALL = 0.00; // also used whenever we aren't feeding
    public static double HOOD_LAST_BALL = 0;
    // Seconds after feeding starts to begin and finish sliding. The servo lags behind this a little.
    public static double HOOD_SLIDE_START = 0.22;
    public static double HOOD_SLIDE_END = 0.35;

    // ---------- Launcher ----------

    // Launcher error (target - actual, in ticks/sec) that is close enough to start launching
    public static double LAUNCH_MIN_ERROR = -38; // this much too fast
    public static double LAUNCH_MAX_ERROR = 24; // this much too slow
    public static int LAUNCH_READY_LOOPS = 2; // loops in a row it has to be close enough

    public static double INCREASE = 10; // manual velocity adjustment per button press

    // The PIDF input is the velocity error (-2800 to 2800 for a goBILDA motor) and the output is
    // motor power (-1 to 1), so P is around .001. Velocity control generally wants I, not D.
    // See doc/launcher-pid-history.md for past values.
    public static PIDFCoefficients launchPID = new PIDFCoefficients(0.005, 0.003, 0.0, 0);
    // AI: When the launcher is more than BRAKE_BAND ticks/sec too fast, use this P for the rest of the
    // error, so it brakes instead of slowly easing off the power. Set it to launchPID's P to turn it off.
    public static double BRAKE_P = 0.02;
    public static double BRAKE_BAND = 25;
    // Only integrate while within this many ticks/sec of target, so spin-up from rest doesn't
    // wind up I and overshoot. Read once at startup: restart the OpMode after changing it.
    public static double LAUNCHER_I_ZONE = 100;

    // Feed-forward, in volts. Friction depends a lot on the condition of the launcher.
    // AI: 12/30/26: measured with 16:24 gearing at 1070-1430 t/s (12:28 was 1.12)
    public static double kStaticFriction = 1.4;
    public static double kDynamicFriction = 1.4;
    // AI: Volts per tick/sec. 12/30/26: measured with 16:24 gearing, not feeding (12:28 was 0.0048)
    public static double kVelocityConstant = 0.005;
    // AI: Volts per tick/sec of target change per second, so the launcher keeps up while the target is
    // moving. 0 = off. 12/30/26: speed changes with 16:24 fit 0.0081 for the 1e-4 disk and 0.0108 for
    // the 1.4e-4 disk. Starting at about half of that because it hasn't been tried while driving yet.
    public static double kAcceleration = 0.008;
    // AI: Limit on how fast the target can count as changing (ticks/sec per second), so that a sudden
    // jump to a new target doesn't give a huge kick
    public static double MAX_TARGET_ACCELERATION = 1000;
    public static double TARGET_ACCELERATION_SMOOTHING = 0.05; // seconds; longer = smoother but later

    // AI: Extra motor power while the balls go through, because each one slows the launcher down and
    // waiting to measure that is too late. 0 = off. Too much makes the launcher fast after the burst.
    public static double FEED_BOOST = 0.2;
    // The gate has to open first: the first ball gets to the wheel about 0.12 to 0.15 s after feeding
    // starts (12/31/26 logs), and boosting before then makes that ball leave too fast.
    public static double FEED_BOOST_DELAY = 0.13; // seconds
    public static double FEED_BOOST_SECONDS = 0.35; // how long it lasts, after the delay

    // Every hub write costs a few ms, so skip launcher power changes too small to matter.
    public static double LAUNCHER_WRITE_DEADBAND = 0.005; // motor power
    // AI: Same for the turret and hood servos. The aim changes by a tiny amount almost every loop, and
    // each change would be another command. The servo signal can't show steps smaller than this anyway.
    public static double SERVO_WRITE_DEADBAND = 0.0005; // servo position

    // If the flywheel encoder stops working, the PID would see 0 speed and go to full power, so cut
    // the power instead.
    public static double MAX_STALE_READ_MS = 250; // longest we keep trusting the last good reading
    public static double NO_SPIN_POWER = 0.3; // if we're powering it at least this much...
    public static double NO_SPIN_VELOCITY = 100; // ...and it still reads slower than this...
    public static double NO_SPIN_MS = 1000; // ...for this long, stop until the OpMode is restarted

    // ---------- Current state ----------
    // Telemetry shows the @Log fields in the order they are declared here.

    @Log.Number(name = "target servo Pos")
    public static double targetServoPos = 0;

    // Robot velocity on the field, before limiting
    @Log.Number(name = "xvelo")
    public static double xVelo = 0;

    @Log.Number(name = "yvelo")
    public static double yVelo = 0;

    // AI: Fastest the robot has driven since Start, in in/s
    @Log.Number(name = "Max speed")
    public static double maxSpeed = 0;

    public static double twist = 0;
    public static Velocity previousVeloSOTM;
    public static Velocity acceleration;

    @Log.Number(name = "Robot Heading")
    public static double robotHead = 0;

    @Log.Number
    public static double Pow = 0; // power the PIDF wants, before the encoder safety check

    @Log.Number(name = "Target Velocity")
    public static double targetVelo = 0;

    @LogConfig.Run(duringInit = true, duringRun = true)
    @Log.Number(name = "Current Velocity")
    public static double currentVelo = 0;

    public static double launcherVelocity = 964; // manual target, used by ManualLaunch
    public static double autoVelocity = 1286; // target based on distance, used by Launch

    public static Pose targetPose = new Pose(0, 0);

    @Log.Number(name = "final hood pose")
    public static double hoodAutoPos = 0.5; // after velocity compensation

    public static double hoodTargetPos = 0.9; // before velocity compensation
    public static double manualHoodPos = 0.9; // changed by the hood buttons, but doesn't move the hood

    @Log.Number(name = "rawdistance")
    public static double distanceToTarget = 0;

    public static double sotmDistanceToTarget = 0;

    @Log.Number(name = "err")
    public static double error = 0; // launcher velocity error

    @Log(name = "Launcher")
    public static String launcherStatus = "ok";

    // ---------- Internals ----------

    private final Robot robot;
    private final boolean hasHardware;
    private Hardware hardware;
    private EncodedMotor<DcMotorEx> launcher;
    private Servo turret1, hood;

    private final PIDFController pidfController;
    private final TurretInterpolator interpolator = new TurretInterpolator();

    private static final ElapsedTime velocityTimer = new ElapsedTime();
    private final ElapsedTime noSpinTimer = new ElapsedTime();
    private final ElapsedTime targetTimer = new ElapsedTime();
    private double lastTargetVelo = 0;
    private double targetAcceleration = 0; // smoothed, in ticks/sec per second
    private int readyLoops = 0; // loops in a row the launcher has been close to its target
    private boolean noSpinFault = false;

    // Last values actually sent to the hub (NaN = nothing sent yet)
    private double lastTurretPos = Double.NaN;
    private double lastHoodPos = Double.NaN;
    private double lastLauncherWrite = Double.NaN;

    public TurretSubsystem(Hardware h, Robot r) {
        hasHardware = Setup.Connected.TURRETSUBSYSTEM;
        robot = r;
        if (hasHardware) {
            hardware = h;
            launcher = h.launcher;
            turret1 = h.turret1;
            hood = h.hood;
            CommandScheduler.register(this);
            launcher.setDirection(DcMotorSimple.Direction.REVERSE);
            launcher.brake(); // AI: coasting made it slow to come down to a lower target
            // The encoder is on the OctoQuad, so the hub must not try to use its own encoder port
            launcher.setRunMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        pidfController = new PIDFController(launchPID, this::feedForward).setIntegralZone(
            LAUNCHER_I_ZONE
        );
    }

    @Override
    public void periodic() {
        // The order matters: some of these use values stored by the ones before them.
        updateAcceleration();
        targetServoPos = getTurretPos();
        targetPose = getTargetPose();
        robotHead = robot.follower.pose().heading();
        maxSpeed = Math.max(maxSpeed, Math.hypot(xVelo, yVelo));
        targetVelo = getVelocityTarget();
        updateTargetAcceleration();

        long readStart = System.nanoTime();
        currentVelo = getActualVelocity();
        LoopTimes.launcherRead = LoopTimes.average(LoopTimes.launcherRead, readStart);

        // Distances first, because the launcher and hood targets are looked up from them
        distanceToTarget = getDistance();
        sotmDistanceToTarget = getSotmDistance();
        autoVelocity = getAutoVelocity();
        hoodTargetPos = getHoodTargetPos();
        error = pidfController.getLastError();
        boolean closeEnough = error >= LAUNCH_MIN_ERROR && error <= LAUNCH_MAX_ERROR;
        readyLoops = closeEnough ? readyLoops + 1 : 0;
        hoodAutoPos = getHoodAutoPos();

        // Only update once per loop: each call advances the PID's I and D terms
        Pow = pidfController.update(currentVelo) - extraBraking();

        long writeStart = System.nanoTime();
        setLauncherPower(checkFlywheelEncoder(Pow));
        LoopTimes.launcherWrite = LoopTimes.average(LoopTimes.launcherWrite, writeStart);
    }

    // ---------- Targeting ----------

    // The hive on our half of the field
    public Pose getTargetPose() {
        return robot.follower.pose().y() < TARGET_SWITCH_THRESHOLD ? HIVE_TARGET1 : HIVE_TARGET2;
    }

    // The hive target, shifted opposite to how far the robot's motion will carry the ball in flight
    public Pose getSotmTargetPose() {
        double vx = getXVelo() + acceleration.vx * ejectiontime;
        double vy = getYVelo() + acceleration.vy * ejectiontime;
        Pose hive = getTargetPose();
        double flightTime = FLIGHT_TIME_BASE + FLIGHT_TIME_PER_INCH * getDistance();
        return new Pose(hive.x() - vx * flightTime, hive.y() - vy * flightTime);
    }

    // Inches to the hive, limited to the range we have data for
    public double getDistance() {
        return clamp(robot.follower.pose().distance(getTargetPose()), MIN_DISTANCE, MAX_DISTANCE);
    }

    // Inches to the SOTM target, limited to the range we have data for
    public double getSotmDistance() {
        return clamp(
            robot.follower.pose().distance(getSotmTargetPose()),
            MIN_DISTANCE,
            MAX_DISTANCE
        );
    }

    // ---------- Robot motion ----------

    public double getXVelo() {
        xVelo = robot.follower.velocity().vx;
        return clamp(xVelo, -MAX_DRIVE_VELOCITY, MAX_DRIVE_VELOCITY);
    }

    public double getYVelo() {
        yVelo = robot.follower.velocity().vy;
        return clamp(yVelo, -MAX_DRIVE_VELOCITY, MAX_DRIVE_VELOCITY);
    }

    // How fast the robot is turning, in rad/s
    public double getTwist() {
        twist = robot.follower.velocity().omega;
        return clamp(twist, -MAX_TWIST, MAX_TWIST);
    }

    private void updateAcceleration() {
        Velocity currentVelocity = robot.follower.velocity();
        double dt = velocityTimer.seconds();
        if (previousVeloSOTM == null || acceleration == null) {
            acceleration = new Velocity(0, 0, 0);
        } else if (dt > 0) {
            // AI: Running average of (change / dt), rearranged so that a tiny dt can't blow it up
            Velocity change = currentVelocity.minus(previousVeloSOTM);
            acceleration = acceleration
                .scale(ACCELERATION_SMOOTHING)
                .plus(change)
                .scale(1 / (ACCELERATION_SMOOTHING + dt));
        }
        previousVeloSOTM = currentVelocity;
        velocityTimer.reset();
    }

    // ---------- Turret ----------

    // Turret angle needed to face the target, in radians from -pi to pi
    public double getTurretAngle() {
        Pose robotPose = robot.follower.pose();
        Pose aimPoint = turretSOTM ? getSotmTargetPose() : getTargetPose();
        double fieldAngle = Math.atan2(aimPoint.y() - robotPose.y(), aimPoint.x() - robotPose.x());

        double heading = MathUtils.normalizeDeltaRadians(robotPose.heading());
        double turnRate = getTwist(); // always called, because it also updates the twist field
        if (headingSOTM) {
            heading += turnRate * TWIST_CONSTANT;
        }
        return MathUtils.normalizeDeltaRadians(fieldAngle - heading);
    }

    // Servo position (TURRET_MIN to TURRET_MAX) that points the turret at the target
    public double getTurretPos() {
        double servoPos = TURRET_CENTER + getTurretAngle() / Math.toRadians(TURRET_RANGE_DEG);

        // The servo turns more than 360 degrees, so near the front two servo positions point the
        // same way. Use the one closest to where the turret already is, so that a target straight
        // ahead doesn't make it flip all the way around. It only swings around at the end of travel.
        double fullTurn = 360 / TURRET_RANGE_DEG;
        double best = servoPos;
        for (double other : new double[] { servoPos - fullTurn, servoPos + fullTurn }) {
            boolean reachable = other >= TURRET_MIN && other <= TURRET_MAX;
            if (reachable && Math.abs(other - lastTurretPos) < Math.abs(best - lastTurretPos)) {
                best = other;
            }
        }
        return clamp(best, TURRET_MIN, TURRET_MAX);
    }

    public void setTurretTarget() {
        setTurretPosition(getTurretPos());
    }

    public void setTurretPosition(double pos) {
        if (Math.abs(pos - lastTurretPos) < SERVO_WRITE_DEADBAND) {
            return;
        }
        long start = System.nanoTime();
        turret1.setPosition(pos);
        LoopTimes.turretServos = LoopTimes.average(LoopTimes.turretServos, start);
        lastTurretPos = pos;
    }

    // ---------- Hood ----------

    // Hood servo position for our distance, before velocity compensation
    public double getHoodTargetPos() {
        return interpolator.getHoodForDistance(hoodSOTM ? sotmDistanceToTarget : distanceToTarget);
    }

    // Hood servo position after velocity compensation
    public double getHoodAutoPos() {
        hoodAutoPos =
            hoodTargetPos +
            burstHoodOffset() +
            (error * hoodCompScalar) / HOOD_POSITION_TO_ANGLE_CONSTANT;
        return clamp(hoodAutoPos, HOOD_MIN, HOOD_MAX);
    }

    // AI: How far to move the hood for the ball that's leaving now
    private double burstHoodOffset() {
        double seconds = robot.intakeSubsystem == null ? 0 : robot.intakeSubsystem.secondsFeeding();
        double slide = clamp(
            (seconds - HOOD_SLIDE_START) / (HOOD_SLIDE_END - HOOD_SLIDE_START),
            0,
            1
        );
        return HOOD_FIRST_BALL + slide * (HOOD_LAST_BALL - HOOD_FIRST_BALL);
    }

    public void setHoodAutoPos() {
        setHoodPosition(getHoodAutoPos());
    }

    public void setHoodPosition(double pos) {
        double limited = clamp(pos, HOOD_MIN, HOOD_MAX);
        if (Math.abs(limited - lastHoodPos) < SERVO_WRITE_DEADBAND) {
            return;
        }
        hood.setPosition(limited);
        lastHoodPos = limited;
    }

    public void increaseHood() {
        manualHoodPos += HOOD_INCREMENT;
    }

    public void decreaseHood() {
        manualHoodPos -= HOOD_INCREMENT;
    }

    // ---------- Launcher ----------

    // Spin at the speed for our distance
    public void Launch() {
        setVelocityTarget(autoVelocity);
    }

    // Spin at the manually adjusted speed
    public void ManualLaunch() {
        setVelocityTarget(launcherVelocity);
    }

    public void increaseVelocity() {
        launcherVelocity += INCREASE;
    }

    public void decreaseVelocity() {
        launcherVelocity -= INCREASE;
    }

    // Launcher velocity for our distance
    public double getAutoVelocity() {
        return interpolator.getSpeedForDistance(
            velocitySOTM ? sotmDistanceToTarget : distanceToTarget
        );
    }

    public void setVelocityTarget(double speed) {
        pidfController.setTarget(speed);
    }

    public double getVelocityTarget() {
        return pidfController.getTarget();
    }

    // AI: Has the launcher been close enough to its target speed for long enough to start launching?
    public boolean isReadyToLaunch() {
        return readyLoops >= LAUNCH_READY_LOOPS;
    }

    // Forget the built-up I term, like when switching to different gains
    public void resetLauncherPid() {
        pidfController.reset();
    }

    // Measured flywheel velocity (without hardware, pretend we're exactly on target)
    public double getActualVelocity() {
        return hasHardware ? robot.localizer.getFlywheelVelocity() : pidfController.getTarget();
    }

    // AI: Power to take away when the launcher is well above its target
    private double extraBraking() {
        double tooFast = currentVelo - targetVelo - BRAKE_BAND;
        return tooFast > 0 ? (BRAKE_P - launchPID.p) * tooFast : 0;
    }

    // AI: How fast the target velocity is changing. Call once per loop, after updating targetVelo.
    private void updateTargetAcceleration() {
        double dt = targetTimer.seconds();
        targetTimer.reset();
        if (dt <= 0) {
            return;
        }
        double change = clamp(
            (targetVelo - lastTargetVelo) / dt,
            -MAX_TARGET_ACCELERATION,
            MAX_TARGET_ACCELERATION
        );
        lastTargetVelo = targetVelo;
        targetAcceleration +=
            ((change - targetAcceleration) * dt) / (TARGET_ACCELERATION_SMOOTHING + dt);
    }

    // Motor power that should follow the target velocity, before any PID correction
    private double feedForward(double target) {
        if (target == 0) {
            return 0;
        }
        double friction = currentVelo != 0 ? kDynamicFriction : kStaticFriction;
        double volts =
            Math.signum(target) * friction +
            kVelocityConstant * target +
            kAcceleration * targetAcceleration;
        double boost =
            robot.intakeSubsystem != null &&
            robot.intakeSubsystem.feedingBetween(
                FEED_BOOST_DELAY,
                FEED_BOOST_DELAY + FEED_BOOST_SECONDS
            )
                ? FEED_BOOST
                : 0;
        return volts / hardware.voltage() + boost;
    }

    // Returns the power that is safe to use: 0 if the flywheel encoder doesn't seem to be working,
    // because the OctoQuad sometimes cuts out.
    private double checkFlywheelEncoder(double power) {
        if (!hasHardware) {
            return power;
        }
        // Never drive it backward: the speed has no sign, so the PID couldn't tell and would run away
        power = Math.max(0, power);
        if (power < NO_SPIN_POWER || currentVelo >= NO_SPIN_VELOCITY) {
            // Either it's spinning, or there's too little power to expect it to
            noSpinTimer.reset();
        } else if (noSpinTimer.milliseconds() > NO_SPIN_MS) {
            noSpinFault = true;
        }
        if (noSpinFault) {
            launcherStatus = "STOPPED: no encoder speed, check the OctoQuad connection";
            return 0;
        }
        if (robot.localizer.msSinceGoodFlywheelRead() > MAX_STALE_READ_MS) {
            noSpinTimer.reset();
            launcherStatus = "STOPPED: OctoQuad not responding";
            return 0;
        }
        launcherStatus = "ok";
        return power;
    }

    private void setLauncherPower(double power) {
        if (!hasHardware) {
            return;
        }
        // Always let an exact 0 through so the launcher can fully stop
        boolean stopping = power == 0 && lastLauncherWrite != 0;
        if (!stopping && Math.abs(power - lastLauncherWrite) < LAUNCHER_WRITE_DEADBAND) {
            return;
        }
        launcher.setPower(power);
        lastLauncherWrite = power;
    }
}
