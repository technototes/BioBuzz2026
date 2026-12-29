package org.firstinspires.ftc.teamcode.bottwo.subsystems;

import static java.lang.Math.clamp;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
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
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.bottwo.Hardware;
import org.firstinspires.ftc.teamcode.bottwo.Robot;
import org.firstinspires.ftc.teamcode.bottwo.Setup;
import org.firstinspires.ftc.teamcode.bottwo.helpers.LoopTimes;
import org.firstinspires.ftc.teamcode.bottwo.helpers.TurretInterpolator;

@Configurable
public class TurretSubsystem implements Loggable, Subsystem {

    final Robot robot;
    Pose HIVE_TARGET1 = new Pose(60, 54);
    Pose HIVE_TARGET2 = new Pose(60, 90);

    public static boolean turretSOTM = true;
    public static boolean velocitySOTM = true;
    public static boolean hoodSOTM = false;
    public static boolean headingSOTM = false;

    public static Velocity previousVeloSOTM;
    private static ElapsedTime velocityTimer = new ElapsedTime();
    public static Velocity acceleration;

    public static double ejectiontime = .07;

    public static double TARGET_SWITCH_THRESHOLD = 72;
    public static double TURRET_CENTER = 0.5;
    public static double TURRET_MIN = 0.01;
    public static double TURRET_MAX = 0.99;
    // Degrees the turret turns as the servo goes from 0 to 1. Servo 0.5 points straight BACK.
    public static double TURRET_RANGE_DEG = 420;
    // Every hub write costs a few ms, so skip launcher power changes too small to matter.
    public static double LAUNCHER_WRITE_DEADBAND = 0.005; // motor power

    @Log.Number(name = "target servo Pos")
    public static double targetServoPos = 0;

    public static double FLIGHT_TIME = 0.74;
    public static double TWIST_CONSTANT = 0.1;

    @Log.Number(name = "xvelo")
    public static double xVelo = 0;

    @Log.Number(name = "yvelo")
    public static double yVelo = 0;

    // @Log.Number(name = "twist")
    public static double twist = 0;

    @Log.Number(name = "Robot Heading")
    public static double robotHead = 0;

    @Log.Number
    public static double Pow = 0;

    //@Log.Number(name = "Turret Heading")
    public static double turretHead = 0;

    @Log.Number(name = "Target Velocity")
    public static double targetVelo = 0;

    @LogConfig.Run(duringInit = true, duringRun = true)
    @Log.Number(name = "Current Velocity")
    public static double currentVelo = 0;

    //  @Log(name = "Target Pose")
    public static Pose targetPose = new Pose(0, 0);

    //@Log(name = "sotm targetPose")
    public static Pose sotmTargetPose = new Pose(0, 0);

    @Log.Number(name = "final hood pose")
    public static double hoodAutoPos = 0.5; // final value we feed into the hood for position

    //@Log.Number(name = "Manual hood pos")
    public static double manualHoodPos = 0.9; // manual hood pos stuff for tuning

    public static double HOOD_INCREMENT = 0.01; // amount to manually adjust hood by for tuning
    public static double HOOD_POSITION_TO_ANGLE_CONSTANT = 43.42105; // did math to get this it is how the position relates to the angle in degrees
    public static double hoodCompScalar = 0.00; // the ratio between our error in velocity ~in the couple of hundreds and the change in hood angle 21-38 degrees;
    public static double HOOD_MIN = 0.57;
    public static double HOOD_MAX = 1;
    public static double INCREASE = 10; // extremely jank increment and  decrement

    // @Log.Number(name = "hood calculated Pos")
    public static double hoodTargetPos = 0.9;

    public static double actualTarget = 0; // target  for manual velocity tuning
    public static double launcherVelocity = 1500;

    //@Log.Number(name = "Auto Velocity")
    public static double autoVelocity = 2000;

    public static double HOOD_REGRESSION_A = -0.0000111607; // 0.00000232206; // slope of hood regression
    public static double HOOD_REGRESSION_B = 0.0145536; // -0.0003136;
    public static double HOOD_REGRESSION_C = 0.22942; // 0.0153873;
    //  public static double HOOD_REGRESSION_D = -0.315317;
    //  public static double HOOD_REGRESSION_E = 3.07; // offset to the slope (y intercept)
    public static double LAUNCHER_REGRESSION_A = -0.0558036; //0.00657618; // slope of launcher regression
    public static double LAUNCHER_REGRESSION_B = 16.08929; //-0.960648;
    public static double LAUNCHER_REGRESSION_C = 1294; //51.54356;

    // public static double LAUNCHER_REGRESSION_D = -1197.91667; // offset to the launcher regression slope (y-intercept)

    //  public static double LAUNCHER_REGRESSION_E = 11400.0909;
    // public static double LAUNCHER_REGRESSION_E_SOTM = 11327.0909;

    @Log.Number(name = "rawdistance")
    public static double distanceToTarget = 0; // distance to the hive we are aiming at in inches

    // @Log.Number(name = "SOTMdistance")
    public static double sotmDistanceToTarget = 0; // distance for sotm

    @Log.Number(name = "err")
    public static double error = 0; // error for launcher velo

    // If the flywheel encoder stops working, the PID would see 0 speed and go to full power, so cut
    // the power instead.
    public static double MAX_STALE_READ_MS = 250; // longest we keep trusting the last good reading
    public static double NO_SPIN_POWER = 0.3; // if we're powering it at least this much...
    public static double NO_SPIN_VELOCITY = 100; // ...and it still reads slower than this...
    public static double NO_SPIN_MS = 1000; // ...for this long, stop until the OpMode is restarted

    @Log(name = "Launcher")
    public static String launcherStatus = "ok";

    private boolean noSpinFault = false;
    private final ElapsedTime noSpinTimer = new ElapsedTime();

    // Last position sent to the turret servos (NaN = nothing sent yet)
    private double lastTurretPos = Double.NaN;
    // Last power actually sent to the hub (NaN = nothing sent yet)
    private double lastLauncherWrite = Double.NaN;

    boolean hasHardware;
    Gamepad gamepad;

    EncodedMotor<DcMotorEx> launcher;
    Servo turret1, hood;
    // This the PIDF controller that's used manage the power.
    // The PIDF values are set in the Config class above.
    private final PIDFController pidfController;
    // The input value is the error of the target velocity that ranges from
    // -2800 to +2800 for a goBilda motor.
    // It's output is a power value in the -1 to +1 range.
    // So, P is probably in the range of .001-ish.
    // For a velocity-targeting PIDF, we probably want an I value, not a D value.
    // 11/24/26 auto-tuned with scripts/launcher.ts (was 0.0024, 0.00013, 0.0, 0)
    public static PIDFCoefficients launchPID = new PIDFCoefficients(0.001, 0.0018, 0.0, 0);
    private Hardware hardware;
    // Stuff used for the Feed Forward function.
    // This one is highly variable, based on the amount of friction in the system

    public static double kStaticFriction = 0.67; // measured 10/12

    public static double kDynamicFriction = 0.45; // measured 10/12

    // This one tends to be somewhere between 0.0035 to 0.005 or so.
    // 11/24/26: measured ~0.006 at 1050-1300 t/s while feeding balls, but that ran ~15-45 t/s
    // over target, so 0.0055 (was 0.0043)
    public static double kVelocityConstant = 0.0055;
    // Only integrate while within this many ticks/sec of target, so spin-up from rest doesn't
    // wind up I and overshoot (it overshot to ~1380 t/s on a 1200 target without this).
    public static double LAUNCHER_I_ZONE = 100;
    public static double MotorResistance = 12 / 9.2;

    public TurretInterpolator interpolator = new TurretInterpolator();

    public static double GetFrictionConstant(boolean inMotion) {
        return inMotion ? kDynamicFriction : kStaticFriction;
    }

    // GoBilda says stall current of 9.2A at 12V, so V = I * R, R = 12 / 9.2 (about 1.3 ohms)
    // As the motor heats up, resistance also increase, so we could increase this a little bit
    // or maybe increase it over time to counteract that, but this is probably good enough.
    public TurretSubsystem(Hardware h, Robot r) {
        hasHardware = Setup.Connected.TURRETSUBSYSTEM;
        robot = r;
        // Do stuff in here
        if (hasHardware) {
            hardware = h;
            launcher = h.launcher;
            turret1 = h.turret1;
            hood = h.hood;
            CommandScheduler.register(this);
            gamepad = null;
            launcher.setDirection(DcMotorSimple.Direction.REVERSE);
            launcher.coast();
            // The encoder is on the OctoQuad, so the hub must not try to use its own encoder port
            launcher.setRunMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        } else {
            launcher = null;
            turret1 = null;
        }
        pidfController = new PIDFController(
            launchPID,
            target ->
                (Math.signum(target) * // signum(<0) = -1, signum(>0) = 1, signum(0) = *0*
                    GetFrictionConstant(currentVelo != 0) +
                    kVelocityConstant * target) /
                hardware.voltage()
        ).setIntegralZone(LAUNCHER_I_ZONE);
    }

    public void Launch() {
        // Spin the motors
        setVelocityTarget(autoVelocity);
    }

    public void ManualLaunch() {
        setVelocityTarget(launcherVelocity);
    }

    // returns the turret angle in radians relative to straight back on the robot, from -pi to pi
    public double getTurretAngle() {
        Pose targetPose = getTargetPose();
        Pose sotmTargetPose = getSotmTargetPose();

        double x, y, robotHead, dx, dy, absoluteAngle, angle, theta; //

        x = robot.follower.pose().x(); // sets x to robots current y position
        y = robot.follower.pose().y(); // sets y to robots current y position
        theta = getTwist();
        robotHead = MathUtils.normalizeDeltaAngle(
            robot.follower.pose().heading(),
            AngleUnit.RADIANS
        );

        if (turretSOTM) {
            dx = sotmTargetPose.x() - x;
            dy = sotmTargetPose.y() - y;
        } else {
            dx = targetPose.x() - x; // differ    ence between target x and robot x
            dy = targetPose.y() - y; // difference between target y and robot y
        }

        absoluteAngle = Math.atan2(dy, dx); // in radians the target angle of the turret relative to the field

        if (headingSOTM) {
            angle = absoluteAngle - (robotHead + theta * TWIST_CONSTANT); // still in radians.......
        } else {
            angle = absoluteAngle - robotHead;
        }
        return MathUtils.normalizeDeltaRadians(angle);
    }

    //returns the distance from the selected hive target in inches
    public double getDistance() {
        Pose robotPose = robot.follower.pose();
        Pose targetPose = getTargetPose();

        double Distance = robotPose.distance(targetPose);

        return clamp(Distance, 24, 75);
    }

    //returns the distance from the sotm target made the clamp slightly bigger cause why not ig
    public double getSotmDistance() {
        Pose robotPose = robot.follower.pose();
        Pose sotmTargetPose = getSotmTargetPose();

        double sotmDistance = robotPose.distance(sotmTargetPose);

        return clamp(sotmDistance, 24, 75);
    }

    // increment ignore how sus this implementation is btw
    public double increaseVelo() {
        actualTarget = launcherVelocity + INCREASE;
        return actualTarget;
    }

    // decrement
    public double decreaseVelo() {
        actualTarget = launcherVelocity - INCREASE;
        return actualTarget;
    }

    // determines which hive target to aim for based on what half of the field we are
    public Pose getTargetPose() {
        double Y;
        Pose targetPose;

        Y = robot.follower.pose().y();

        if (Y < TARGET_SWITCH_THRESHOLD) {
            targetPose = HIVE_TARGET1;
        } else {
            targetPose = HIVE_TARGET2;
        }

        return targetPose;
    }

    // gets our predicted pose by shifting the hive target by our velocity multiplied times our flight time (might have to make flight time a function we will see)
    public Pose getSotmTargetPose() {
        double Y, dx, dy;
        Pose sotmTargetPose;

        Y = robot.follower.pose().y();
        dx = getXVelo() + acceleration.vx * ejectiontime;
        dy = getYVelo() + acceleration.vy * ejectiontime;

        Pose targetPose;
        if (Y < TARGET_SWITCH_THRESHOLD) {
            targetPose = HIVE_TARGET1;
        } else {
            targetPose = HIVE_TARGET2;
        }

        sotmTargetPose = new Pose(
            targetPose.x() - dx * FLIGHT_TIME,
            targetPose.y() - dy * FLIGHT_TIME
        );
        /*
        if (Y < TARGET_SWITCH_THRESHOLD) {
            sotmTargetPose = new Pose(
                HIVE_TARGET1.x() - dx * FLIGHT_TIME,
                HIVE_TARGET1.y() - dy * FLIGHT_TIME
            );
        } else {
            sotmTargetPose = new Pose(
                HIVE_TARGET2.x() - dx * FLIGHT_TIME,
                HIVE_TARGET2.y() - dy * FLIGHT_TIME
            );
        }
*/
        return sotmTargetPose;
    }

    // takes our final turret angle does some math and returns a value in servo position aka 0-1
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
        servoPos = best;

        return clamp(servoPos, TURRET_MIN, TURRET_MAX);
    }

    public void setTurretTarget() {
        setTurretPosition(getTurretPos());
    }

    public void increaseVelocity() {
        launcherVelocity = increaseVelo();
    }

    public void decreaseVelocity() {
        launcherVelocity = decreaseVelo();
    }

    public void increaseHood() {
        manualHoodPos = manualHoodPos + HOOD_INCREMENT;
    }

    public void decreaseHood() {
        manualHoodPos = manualHoodPos - HOOD_INCREMENT;
    }

    // returns the target angle we want our hood to be at in degrees before we compensate for velocity
    public double getHoodTargetPos() {
        double x = hoodSOTM ? sotmDistanceToTarget : distanceToTarget;

        hoodTargetPos =
            HOOD_REGRESSION_A * Math.pow(x, 2) + HOOD_REGRESSION_B * x + HOOD_REGRESSION_C; //* Math.pow() +
        // HOOD_REGRESSION_D * x +
        //    HOOD_REGRESSION_E; // we run our distance into our regression formula

        return hoodTargetPos;
    }

    public double getHoodInterpolated() {
        double dist = hoodSOTM ? sotmDistanceToTarget : distanceToTarget;
        return interpolator.getHoodForDistance(dist);
    }

    //returns the target servo position for our hood before we compensate for velocity
    /* public double getHoodTargetPos() {
        hoodTargetPos =
            HOOD_MAX - (hoodTargetAngle - HOOD_DOWN_ANGLE) / HOOD_POSITION_TO_ANGLE_CONSTANT; // basically shifting and scaling it to work

        return clamp(hoodTargetPos, HOOD_MIN, HOOD_MAX); // clamping it so the servo doesnt rebel from the rest of the robot
    } */

    // returns the final position in servo position (0-1) that we want our hood servo to be at after velocity compensation
    public double getHoodAutoPos() {
        hoodAutoPos =
            /*hoodTargetPos commented out for manual testing*/ manualHoodPos +
            (error * hoodCompScalar) / HOOD_POSITION_TO_ANGLE_CONSTANT; // takes our target and subtracts our error times a scalar
        return clamp(hoodAutoPos, HOOD_MIN, HOOD_MAX); // clamp it again so it doesnt try and unionize (i think you only need to clamp it once but by doing it twice both the compensated and uncompensated values are actually usable)
    }

    public void setHoodAutoPos() {
        setHoodPos(getHoodAutoPos());
    }

    @Override
    public void periodic() {
        updateAcceleration(true);
        targetServoPos = getTurretPos();
        targetPose = getTargetPose();
        robotHead = robot.follower.pose().heading();
        targetVelo = getVelocityTarget();
        long readStart = System.nanoTime();
        currentVelo = getActualVelocity();
        LoopTimes.launcherRead = LoopTimes.average(LoopTimes.launcherRead, readStart);
        autoVelocity = getAutoVelocity();
        distanceToTarget = getDistance();
        hoodAutoPos = getHoodAutoPos();
        getHoodTargetPos();
        getHoodAutoPos();
        sotmDistanceToTarget = getSotmDistance();
        error = pidfController.getLastError();

        // Add an item to the array and update the index for the next update to the 'circular' array
        double power = pidfController.update(currentVelo);
        Pow = pidfController.update(currentVelo);
        long writeStart = System.nanoTime();
        setLauncherPower(checkFlywheelEncoder(power));
        LoopTimes.launcherWrite = LoopTimes.average(LoopTimes.launcherWrite, writeStart);
    }

    // Returns the power that is safe to use: 0 if the flywheel encoder doesn't seem to be working
    // The real reason for this is because the octoquad sometimes cuts out, apparently. If that's
    // the case, this is a bunch of AI generated safeguard code.
    private double checkFlywheelEncoder(double power) {
        if (!hasHardware) {
            return power;
        }
        // Never drive it backward: the speed has no sign, so the PID couldn't tell and would run away
        power = Math.max(0, power);
        // If we're not setting the power very high, don't worry about a failed Octoquad read.
        // Also, if the current velocity is high enough to be considered a successful read.
        if (power < NO_SPIN_POWER || currentVelo >= NO_SPIN_VELOCITY) {
            noSpinTimer.reset();
        } else if (noSpinTimer.milliseconds() > NO_SPIN_MS) {
            // Only trigger a "Womp womp" if it's been offline for a "long time" [NO_SPIN_MS]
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

    private double getMotor1Current() {
        return hasHardware ? launcher.getAmperage(CurrentUnit.AMPS) : 0;
    }

    private double getActualVelocity() {
        if (hasHardware) {
            return robot.localizer.getFlywheelVelocity();
        } else {
            return pidfController.getTarget(); // Not a Number
        }
    }

    // takes distance and returns AUTO_VELOCITY by plugging it into the regression
    public double getAutoVelocity() {
        double x = velocitySOTM ? sotmDistanceToTarget : distanceToTarget;

        autoVelocity =
            LAUNCHER_REGRESSION_A * Math.pow(x, 2) +
            LAUNCHER_REGRESSION_B * x +
            LAUNCHER_REGRESSION_C; //* Math.pow(x, 2) +
        //   LAUNCHER_REGRESSION_D * x +
        // LAUNCHER_REGRESSION_E; // comment when use SOTM
        //  LAUNCHER_REGRESSION_E_SOTM;
        return autoVelocity;
    }

    public double getInterpolatedVelocity() {
        double dist = velocitySOTM ? sotmDistanceToTarget : distanceToTarget;
        return interpolator.getSpeedForDistance(dist);
    }

    // Explicitly set the target velocity for the motors
    public void setVelocityTarget(double speed) {
        pidfController.setTarget(speed);
    }

    public void setTurretPosition(double pos) {
        long start = System.nanoTime();
        turret1.setPosition(pos);
        LoopTimes.turretServos = LoopTimes.average(LoopTimes.turretServos, start);
        lastTurretPos = pos;
    }

    //gets our x velocity in in/s clamping it to not make the launcher have a seizure
    public double getXVelo() {
        xVelo = robot.follower.velocity().vx;
        return clamp(xVelo, -100, 100);
    }

    //gets our y velocity in in/s clamping it to not make the launcher have a seizure
    public double getYVelo() {
        yVelo = robot.follower.velocity().vy;
        return clamp(yVelo, -100, 100);
    }

    public double getTwist() {
        twist = robot.follower.velocity().omega;
        return clamp(twist, -10, 10);
    }

    /*
    public Velocity getAcceleration(boolean update) {
        com.pedropathing.math.Velocity currentVelocity = robot.follower.velocity();
        if (previousVeloSOTM != null && update) {
            Velocity changeVelocity = currentVelocity.minus(previousVeloSOTM);
            double changeTime = velocityTimer.seconds();
            previousVeloSOTM = currentVelocity;
            velocityTimer.reset();
            acceleration = changeVelocity.scale(1 / changeTime);
        } else if (previousVeloSOTM == null) {
            previousVeloSOTM = currentVelocity;
            velocityTimer.reset();
            acceleration = currentVelocity;
        }
        return acceleration;
    }
     */

    public void updateAcceleration(boolean update) {
        Velocity currentVelocity = robot.follower.velocity();
        if (previousVeloSOTM != null && update) {
            Velocity changeVelocity = currentVelocity.minus(previousVeloSOTM);
            double changeTime = velocityTimer.seconds();
            previousVeloSOTM = currentVelocity;
            velocityTimer.reset();
            acceleration = changeVelocity.scale(1 / changeTime);
        } else if (previousVeloSOTM == null) {
            previousVeloSOTM = currentVelocity;
            velocityTimer.reset();
            acceleration = new Velocity(0, 0, 0);
        }
    }

    private void setHoodPos(double pos) {
        hood.setPosition(pos);
    }

    // Returns the current target velocity (which may be set explicitly, or automatically)
    public double getVelocityTarget() {
        return pidfController.getTarget();
    }

    private void setLauncherPower(double power) {
        if (hasHardware) {
            // Always let an exact 0 through so the launcher can fully stop
            boolean stopping = power == 0 && lastLauncherWrite != 0;
            if (!stopping && Math.abs(power - lastLauncherWrite) < LAUNCHER_WRITE_DEADBAND) {
                return;
            }
            launcher.setPower(power);
            lastLauncherWrite = power;
        }
    }
}
