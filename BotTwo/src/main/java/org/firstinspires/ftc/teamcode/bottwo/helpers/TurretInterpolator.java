package org.firstinspires.ftc.teamcode.bottwo.helpers;

import com.bylazar.configurables.annotations.Configurable;
import com.technototes.library.util.Interpolation.InterpolatingTreeMap;
import com.technototes.library.util.Interpolation.Interpolator;
import com.technototes.library.util.Interpolation.InverseInterpolator;

@Configurable
public class TurretInterpolator {

    public static double DEFAULT_SPEED = 964;
    public static double MIN_SPEED = 200;
    public static double MAX_SPEED = 1736;

    public static double DEFAULT_HOOD = 0.75;
    public static double MIN_HOOD = 0.62;
    public static double MAX_HOOD = 1.0;

    InterpolatingTreeMap<Double, Double> distanceToSpeed;
    InterpolatingTreeMap<Double, Double> distanceToHood;

    public TurretInterpolator() {
        distanceToSpeed = new InterpolatingTreeMap<>(
            InverseInterpolator.forDouble(),
            Interpolator.forDouble()
        );
        distanceToHood = new InterpolatingTreeMap<>(
            InverseInterpolator.forDouble(),
            Interpolator.forDouble()
        );

        // AI: Distance to Speed observed values. Speeds were observed with 12:28 launcher gearing, then
        // multiplied by 9/14 for 16:24 (12/30/26) to keep the same wheel speed.
        entry(24, 1093, 0.64);
        entry(28, 1096, 0.70);
        entry(32, 1099, 0.75);
        entry(36, 1119, 0.79);
        entry(40, 1138, 0.775);
        entry(44, 1164, 0.79);
        entry(52, 1189, 0.91);
        entry(60, 1234, 0.98);
        entry(68, 1254, 1.00);
        // This is the extreme
        // and it's just manually entered, not actually observed!
        entry(75, 1286, 1.00);
    }

    // Helper for interpolation data entry
    private void entry(double d, double v, double h) {
        distanceToSpeed.put(d, v);
        distanceToHood.put(d, h);
    }

    public double getSpeedForDistance(double dist) {
        Double speed = distanceToSpeed.get(dist);
        if (speed == null || speed.isNaN() || speed.isInfinite()) {
            return DEFAULT_SPEED;
        }
        return Math.clamp(speed, MIN_SPEED, MAX_SPEED);
    }

    public double getHoodForDistance(double dist) {
        Double hood = distanceToHood.get(dist);
        if (hood == null || hood.isNaN() || hood.isInfinite()) {
            return DEFAULT_HOOD;
        }
        return Math.clamp(hood, MIN_HOOD, MAX_HOOD);
    }
}
