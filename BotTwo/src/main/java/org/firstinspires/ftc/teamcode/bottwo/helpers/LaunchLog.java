// Created by Claude (AI)

package org.firstinspires.ftc.teamcode.bottwo.helpers;

import android.content.Context;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.WebHandlerManager;
import fi.iki.elonen.NanoHTTPD;
import java.util.Locale;
import org.firstinspires.ftc.ftccommon.external.WebHandlerRegistrar;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.bottwo.Hardware;
import org.firstinspires.ftc.teamcode.bottwo.Robot;
import org.firstinspires.ftc.teamcode.bottwo.subsystems.TurretSubsystem;

/**
 * Records the launcher every loop while MainTele runs. It never commands anything.
 *
 * <p>Download from http://(robot):8080/launchlog/csv after stopping the OpMode. The log lives in
 * memory: restarting the Robot Controller app, or starting MainTele again, erases it.
 *
 * <p>t is when the OctoQuad was read, pos and vel are that reading, and target/power/volt are what
 * the controller used on the same loop. amps is blank on loops that didn't read it. feed is whether
 * balls are being fed, and button is whether the driver is holding the launch button. vx and vy are the
 * robot's velocity on the field in in/s. linkfixes counts ShooterOctoQuadLocalizer.linkFixes.
 */
@Configurable
public final class LaunchLog {

    // Off to save loop time, which leaves the amps column blank
    public static boolean LOG_AMPS = false;
    // Reading current is a slow hub command, so only do it this often. 0 = every loop.
    public static double AMPS_READ_MS = 50;

    // Ring buffer: keeps the newest N loops (several minutes).
    private static final int N = 30000;
    private static final long[] sNanos = new long[N];
    private static final int[] sPos = new int[N];
    private static final float[] sVel = new float[N],
        sTarget = new float[N],
        sPower = new float[N],
        sVolt = new float[N],
        sAmps = new float[N];
    private static final boolean[] sFeed = new boolean[N],
        sButton = new boolean[N];
    private static final float[] sVx = new float[N],
        sVy = new float[N];
    private static final int[] sLinkFixes = new int[N];

    // Only the OpMode thread writes this, after filling in the row, so the web thread never has to
    // lock (and can't stall the robot's loop).
    private static volatile int count = 0;
    private static volatile String header = "";
    private static final ElapsedTime ampsTimer = new ElapsedTime();

    private LaunchLog() {}

    /** Clear the log. Call once, when the OpMode starts. */
    public static void begin() {
        count = 0;
        header = String.format(
            Locale.US,
            "# p=%s i=%s d=%s kS=%s kD=%s kV=%s kA=%s izone=%s velSampleMs=%s accelSmoothing=%s readyLoops=%s\n",
            TurretSubsystem.launchPID.p,
            TurretSubsystem.launchPID.i,
            TurretSubsystem.launchPID.d,
            TurretSubsystem.kStaticFriction,
            TurretSubsystem.kDynamicFriction,
            TurretSubsystem.kVelocityConstant,
            TurretSubsystem.kAcceleration,
            TurretSubsystem.LAUNCHER_I_ZONE,
            ShooterOctoQuadLocalizer.FLYWHEEL_SAMPLE_MS,
            TurretSubsystem.ACCELERATION_SMOOTHING,
            TurretSubsystem.LAUNCH_READY_LOOPS
        );
    }

    /** Record one row. Call at the top of runLoop, before anything changes the target. */
    public static void sample(Hardware hw, Robot robot, boolean launchPressed) {
        if (hw.launcher == null || hw.transfer2 == null || robot.localizer == null) {
            return;
        }
        int k = count % N;
        sNanos[k] = robot.localizer.getFlywheelReadNanos();
        sPos[k] = robot.localizer.getFlywheelPosition();
        sVel[k] = (float) robot.localizer.getFlywheelVelocity();
        sTarget[k] = (float) TurretSubsystem.targetVelo;
        sPower[k] = (float) hw.launcher.getPower();
        sVolt[k] = (float) hw.voltage(); // cached, see Hardware.VOLTAGE_REFRESH_MS
        sAmps[k] = Float.NaN;
        if (LOG_AMPS && ampsTimer.milliseconds() >= AMPS_READ_MS) {
            ampsTimer.reset();
            sAmps[k] = (float) hw.launcher.getAmperage(CurrentUnit.AMPS);
        }
        // Only Feed() runs transfer2 forward. The launch button isn't enough to go by, because
        // LaunchCommand waits for the launcher to get up to speed.
        sFeed[k] = hw.transfer2.getPower() > 0;
        sButton[k] = launchPressed;
        sVx[k] = (float) TurretSubsystem.xVelo;
        sVy[k] = (float) TurretSubsystem.yVelo;
        sLinkFixes[k] = ShooterOctoQuadLocalizer.linkFixes;
        count++;
    }

    private static String csv() {
        int to = count;
        int from = Math.max(0, to - N);
        StringBuilder sb = new StringBuilder((to - from) * 56 + 256);
        sb.append(header).append("t,pos,vel,target,power,volt,amps,feed,button,vx,vy,linkfixes\n");
        for (int s = from; s < to; s++) {
            int k = s % N;
            sb.append(
                String.format(
                    Locale.US,
                    "%.5f,%d,%.1f,%.1f,%.4f,%.3f,%s,%d,%d,%.1f,%.1f,%d\n",
                    (sNanos[k] - sNanos[from % N]) / 1e9,
                    sPos[k],
                    sVel[k],
                    sTarget[k],
                    sPower[k],
                    sVolt[k],
                    Float.isNaN(sAmps[k]) ? "" : String.format(Locale.US, "%.3f", sAmps[k]),
                    sFeed[k] ? 1 : 0,
                    sButton[k] ? 1 : 0,
                    sVx[k],
                    sVy[k],
                    sLinkFixes[k]
                )
            );
        }
        return sb.toString();
    }

    @WebHandlerRegistrar
    public static void attachWebHandlers(Context context, WebHandlerManager manager) {
        manager.register("/launchlog/csv", session ->
            NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.OK, "text/csv", csv())
        );
    }
}
