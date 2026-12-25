package org.firstinspires.ftc.teamcode.bottwo.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.bottwo.Setup;
import org.firstinspires.ftc.teamcode.bottwo.subsystems.TurretSubsystem;

/*
 * Finds TURRET_RANGE_DEG, TURRET_CENTER, TURRET_MIN and TURRET_MAX. Only the turret moves.
 *
 * The turret can point straight forward from two servo positions, exactly one full turn apart.
 * Line it up on both and record them, and the range and center can be worked out exactly.
 *
 * The new numbers are used by MainTele right away, but are lost when the robot restarts, so copy
 * them into TurretSubsystem.
 */
@TeleOp(name = "Turret Tune", group = "Test")
public class TurretTune extends LinearOpMode {

    static final double MOVE_SPEED = 0.15; // servo position per second when going to a preset
    static final double JOG_SPEED = 0.08; // servo position per second at full stick

    enum Goal {
        BACK,
        FORWARD_LOW,
        FORWARD_HIGH,
        JOG,
    }

    @Override
    public void runOpMode() {
        ServoImplEx turret = hardwareMap.get(ServoImplEx.class, Setup.HardwareNames.TURRET_SERVO1);
        // Must match the range used for turret1 in Hardware, or the numbers won't carry over
        turret.setPwmRange(new PwmControl.PwmRange(500, 2500));
        double startRange = TurretSubsystem.TURRET_RANGE_DEG;
        double startCenter = TurretSubsystem.TURRET_CENTER;
        double startMin = TurretSubsystem.TURRET_MIN;
        double startMax = TurretSubsystem.TURRET_MAX;

        telemetry.addLine("Only the turret moves in this test.");
        telemetry.addLine("Point the turret straight BACK by hand first:");
        telemetry.addLine("the first move after Start is full speed.");
        telemetry.update();
        waitForStart();

        Goal goal = Goal.BACK;
        double pos = TurretSubsystem.TURRET_CENTER;
        double low = Double.NaN;
        double high = Double.NaN;
        String message = "";
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = Math.min(timer.seconds(), 0.1);
            timer.reset();

            // Go to a preset
            if (gamepad1.dpadUpWasPressed()) {
                goal = Goal.BACK;
            }
            if (gamepad1.dpadLeftWasPressed()) {
                goal = Goal.FORWARD_LOW;
            }
            if (gamepad1.dpadRightWasPressed()) {
                goal = Goal.FORWARD_HIGH;
            }

            // Change the ratio directly. At a forward preset the turret moves as this changes.
            if (gamepad1.leftBumperWasPressed()) {
                TurretSubsystem.TURRET_RANGE_DEG -= 1;
            }
            if (gamepad1.rightBumperWasPressed()) {
                TurretSubsystem.TURRET_RANGE_DEG += 1;
            }

            // Move by hand
            double stick = gamepad1.left_stick_x;
            if (Math.abs(stick) > 0.05) {
                goal = Goal.JOG;
                pos += stick * JOG_SPEED * dt;
            }

            double halfTurn = 180 / TurretSubsystem.TURRET_RANGE_DEG;
            double target = pos;
            if (goal == Goal.BACK) {
                target = TurretSubsystem.TURRET_CENTER;
            } else if (goal == Goal.FORWARD_LOW) {
                target = TurretSubsystem.TURRET_CENTER - halfTurn;
            } else if (goal == Goal.FORWARD_HIGH) {
                target = TurretSubsystem.TURRET_CENTER + halfTurn;
            }
            double step = MOVE_SPEED * dt;
            pos += Math.max(-step, Math.min(step, target - pos));
            pos = Math.max(0, Math.min(1, pos));
            turret.setPosition(pos);

            // Record the two straight-forward positions
            if (gamepad1.xWasPressed()) {
                low = pos;
                message = "Recorded forward, low side";
            }
            if (gamepad1.bWasPressed()) {
                high = pos;
                message = "Recorded forward, high side";
            }
            if (!Double.isNaN(low) && !Double.isNaN(high)) {
                double range = 360 / (high - low);
                if (range >= 360 && range <= 600) {
                    TurretSubsystem.TURRET_RANGE_DEG = range;
                    TurretSubsystem.TURRET_CENTER = (low + high) / 2;
                    message = "Range and center set from both forward positions";
                } else {
                    message = "Those can't both be forward, record them again";
                }
                low = Double.NaN;
                high = Double.NaN;
            }

            // Record the limits
            if (gamepad1.aWasPressed()) {
                if (pos < TurretSubsystem.TURRET_CENTER) {
                    TurretSubsystem.TURRET_MIN = pos;
                    message = "Low limit set";
                } else {
                    TurretSubsystem.TURRET_MAX = pos;
                    message = "High limit set";
                }
            }

            if (gamepad1.yWasPressed()) {
                TurretSubsystem.TURRET_RANGE_DEG = startRange;
                TurretSubsystem.TURRET_CENTER = startCenter;
                TurretSubsystem.TURRET_MIN = startMin;
                TurretSubsystem.TURRET_MAX = startMax;
                low = Double.NaN;
                high = Double.NaN;
                message = "Everything put back to how it started";
            }

            double range = TurretSubsystem.TURRET_RANGE_DEG;
            double center = TurretSubsystem.TURRET_CENTER;
            telemetry.addData("Servo", "%.4f (%s)", pos, goal);
            telemetry.addData("Degrees from back", "%.1f", (pos - center) * range);
            telemetry.addLine();
            telemetry.addData("TURRET_RANGE_DEG", "%.2f", range);
            telemetry.addData("TURRET_CENTER", "%.4f", center);
            telemetry.addData("TURRET_MIN", "%.4f", TurretSubsystem.TURRET_MIN);
            telemetry.addData("TURRET_MAX", "%.4f", TurretSubsystem.TURRET_MAX);
            telemetry.addData(
                "Degrees past forward",
                "low %.1f, high %.1f",
                (center - TurretSubsystem.TURRET_MIN) * range - 180,
                (TurretSubsystem.TURRET_MAX - center) * range - 180
            );
            telemetry.addData("Forward recorded", "low %.4f, high %.4f", low, high);
            telemetry.addLine(message);
            telemetry.addLine();
            telemetry.addLine("Dpad: left/right = forward low/high, up = back");
            telemetry.addLine("Left stick = move slowly");
            telemetry.addLine("X / B = record forward on low / high side");
            telemetry.addLine("A = set limit here, Y = undo everything");
            telemetry.addLine("Bumpers = range -1 / +1 degree");
            telemetry.update();
        }
    }
}
