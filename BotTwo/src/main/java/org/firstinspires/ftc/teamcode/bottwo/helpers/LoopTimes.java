package org.firstinspires.ftc.teamcode.bottwo.helpers;

import com.technototes.library.logger.Log;
import com.technototes.library.logger.Loggable;

// Shows how many milliseconds each hub-heavy part of the loop takes (smoothed), to find what is slow.
public class LoopTimes implements Loggable {

    @Log.Number(name = "ms odo+drive")
    public static double drive = 0; // OctoQuad read plus the drive motor writes

    @Log.Number(name = "ms launcher read")
    public static double launcherRead = 0;

    @Log.Number(name = "ms launcher write")
    public static double launcherWrite = 0;

    @Log.Number(name = "ms turret servos")
    public static double turretServos = 0;

    // Mixes the time since startNanos (from System.nanoTime()) into a running average
    public static double average(double old, long startNanos) {
        return old * 0.9 + ((System.nanoTime() - startNanos) / 1e6) * 0.1;
    }
}
