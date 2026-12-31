// Created by Claude (AI)

package org.firstinspires.ftc.teamcode.bottwo.opmodes;

import android.content.Context;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.WebHandlerManager;
import com.technototes.library.command.CommandScheduler;
import com.technototes.library.logger.Log;
import com.technototes.library.logger.Loggable;
import com.technototes.library.structure.CommandOpMode;
import fi.iki.elonen.NanoHTTPD;
import java.util.Locale;
import org.firstinspires.ftc.ftccommon.external.WebHandlerRegistrar;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.bottwo.Hardware;
import org.firstinspires.ftc.teamcode.bottwo.PedroConstants;
import org.firstinspires.ftc.teamcode.bottwo.Setup;
import org.firstinspires.ftc.teamcode.bottwo.commands.PedroDriver;
import org.firstinspires.ftc.teamcode.bottwo.helpers.ShooterOctoQuadLocalizer;
import org.firstinspires.ftc.teamcode.bottwo.subsystems.DriveBaseSubsystem;
import org.firstinspires.ftc.teamcode.bottwo.subsystems.IntakeSubsystem;

/** written by ai to test/tune for transfer values
/**
 * Logs how hard the intake and transfer motors work with different numbers of balls, to find out
 * whether transfer 1 can tell when we're full, and whether the balls stay put with the hold weaker
 * or off.
 *
 * <p>The launcher is never powered and the gate stays closed, so this is safe without a flywheel.
 * Tell it how many balls are loaded with the dpad: it can't count them (that's what this is for).
 *
 * <p>Download from http://(robot):8080/transferlog/csv after stopping the OpMode. Restarting the
 * Robot Controller app, or starting this OpMode again, erases the log.
 */
@TeleOp(name = "Transfer Test", group = "Test")
public class TransferTest extends CommandOpMode implements Loggable {

    // Transfer 1 powers to try while holding. The first is what MainTele uses.
    private static final double[] HOLD_FRACTIONS = { 1, 0.6, 0.3, 0 };

    private enum Mode {
        HOLD,
        INTAKE,
        SPIT,
    }

    @Log(name = "Balls loaded (dpad left/right)")
    public String ballsLine = "0";

    @Log(name = "Transfer 1 hold power (Y)")
    public String holdLine = "";

    @Log(name = "Amps transfer1 / transfer2 / intake")
    public String ampsLine = "";

    @Log(name = "Marks (A = a ball moved or fell out)")
    public int marks = 0;

    @Log(name = "Controls")
    public String help = "RT intake, X spit, LT ramp down, sticks drive";

    private Hardware hardware;
    private DcMotorEx intake, transfer1, transfer2;
    private int balls = 0;
    private int holdIndex = 0;
    private int slowRead = 0;
    private String lastOutputs = "";
    private double transfer2Amps, intakeAmps;
    private final double[] hubAmps = new double[2];

    @Override
    public void uponInit() {
        hardware = new Hardware(hardwareMap);
        // Same directions as IntakeSubsystem
        intake = hardwareMap.get(DcMotorEx.class, Setup.HardwareNames.INTAKE_MOTOR);
        transfer1 = hardwareMap.get(DcMotorEx.class, Setup.HardwareNames.TRANSFER_MOTOR1);
        transfer2 = hardwareMap.get(DcMotorEx.class, Setup.HardwareNames.TRANSFER_MOTOR2);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer1.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer2.setDirection(DcMotorSimple.Direction.FORWARD);

        Follower follower = PedroConstants.create(
            hardwareMap,
            new ShooterOctoQuadLocalizer(hardwareMap, PedroConstants.localizerConfig)
        );
        new DriveBaseSubsystem(follower); // registers itself, and updates the follower every loop
        CommandScheduler.scheduleJoystick(
            new PedroDriver(follower, driverGamepad.leftStick, driverGamepad.rightStick)
        );
    }

    @Override
    public void uponStart() {
        count = 0;
    }

    @Override
    public void runLoop() {
        if (gamepad1.dpadRightWasPressed()) {
            balls++;
        }
        if (gamepad1.dpadLeftWasPressed() && balls > 0) {
            balls--;
        }
        if (gamepad1.yWasPressed()) {
            holdIndex = (holdIndex + 1) % HOLD_FRACTIONS.length;
        }
        if (gamepad1.aWasPressed()) {
            marks++;
        }

        double holdPower = IntakeSubsystem.TRANSFER1_HOLD_VELOCITY * HOLD_FRACTIONS[holdIndex];
        Mode mode = Mode.HOLD;
        if (gamepad1.x) {
            mode = Mode.SPIT;
        } else if (gamepad1.right_trigger > 0.5) {
            mode = Mode.INTAKE;
        }
        switch (mode) {
            case INTAKE:
                // Always intake with the normal transfer power, like MainTele
                setOutputs(
                    IntakeSubsystem.INTAKE_VELOCITY,
                    IntakeSubsystem.TRANSFER1_HOLD_VELOCITY,
                    IntakeSubsystem.TRANSFER2_HOLD_VELOCITY
                );
                break;
            case SPIT:
                setOutputs(
                    IntakeSubsystem.REGURGITATE_VELOCITY,
                    IntakeSubsystem.REGURGITATE_VELOCITY,
                    IntakeSubsystem.REGURGITATE_VELOCITY
                );
                break;
            default:
                setOutputs(
                    IntakeSubsystem.REJECT_VELOCITY,
                    holdPower,
                    IntakeSubsystem.TRANSFER2_HOLD_VELOCITY
                );
        }

        record(mode);
        ballsLine = String.valueOf(balls);
        holdLine = String.format(Locale.US, "%.2f", holdPower);
    }

    // Only sends commands when something changed, because each one costs a few ms
    private void setOutputs(double intakePower, double transfer1Power, double transfer2Power) {
        boolean rampDown = gamepad1.left_trigger > 0.5;
        String outputs = intakePower + "," + transfer1Power + "," + transfer2Power + "," + rampDown;
        if (outputs.equals(lastOutputs)) {
            return;
        }
        lastOutputs = outputs;
        hardware.gate.setPosition(IntakeSubsystem.BLOCK_POSITION);
        hardware.ramp.setPosition(
            rampDown ? IntakeSubsystem.RAMP_DOWN_POS : IntakeSubsystem.RAMP_UP_POS
        );
        intake.setPower(intakePower);
        transfer1.setPower(transfer1Power);
        transfer2.setPower(transfer2Power);
    }

    private void record(Mode mode) {
        // Transfer 1 every loop. The rest take turns, because reading current is slow.
        double transfer1Amps = transfer1.getCurrent(CurrentUnit.AMPS);
        if (slowRead == 0) {
            transfer2Amps = transfer2.getCurrent(CurrentUnit.AMPS);
        } else if (slowRead == 1) {
            intakeAmps = intake.getCurrent(CurrentUnit.AMPS);
        } else if (slowRead - 2 < hardware.hubs.size()) {
            hubAmps[slowRead - 2] = hardware.hubs.get(slowRead - 2).getCurrent(CurrentUnit.AMPS);
        }
        slowRead = (slowRead + 1) % 4;

        int k = count % N;
        sNanos[k] = System.nanoTime();
        sState[k] = new int[] {
            mode.ordinal(),
            balls,
            marks,
            transfer1.getCurrentPosition(),
            (int) transfer1.getVelocity(),
        };
        sValues[k] = new float[] {
            (float) transfer1.getPower(),
            (float) transfer1Amps,
            (float) transfer2Amps,
            (float) intakeAmps,
            (float) hardware.voltage(),
            (float) hubAmps[0],
            (float) hubAmps[1],
            (float) Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y),
            Math.abs(gamepad1.right_stick_x),
        };
        count++;
        ampsLine = String.format(
            Locale.US,
            "%.2f / %.2f / %.2f",
            transfer1Amps,
            transfer2Amps,
            intakeAmps
        );
    }

    @Override
    public void end() {
        intake.setPower(0);
        transfer1.setPower(0);
        transfer2.setPower(0);
    }

    // ---------- Log ----------

    // Ring buffer: keeps the newest N loops (several minutes). Only the OpMode thread writes, and it
    // updates count after the row is filled in, so the web thread never has to lock.
    private static final int N = 30000;
    private static final long[] sNanos = new long[N];
    private static final int[][] sState = new int[N][];
    private static final float[][] sValues = new float[N][];
    private static volatile int count = 0;

    private static String csv() {
        int to = count;
        int from = Math.max(0, to - N);
        StringBuilder sb = new StringBuilder((to - from) * 90 + 256);
        sb.append(
            "# mode: 0=hold 1=intake 2=spit. t2amps, inamps and hub amps are the latest reading\n"
        );
        sb.append("t,mode,balls,marks,t1pos,t1vel,t1pow,t1amps,t2amps,inamps,volt,hub0,hub1,");
        sb.append("drive,turn\n");
        for (int s = from; s < to; s++) {
            int k = s % N;
            sb.append(String.format(Locale.US, "%.4f", (sNanos[k] - sNanos[from % N]) / 1e9));
            for (int v : sState[k]) {
                sb.append(',').append(v);
            }
            for (float v : sValues[k]) {
                sb.append(String.format(Locale.US, ",%.3f", v));
            }
            sb.append('\n');
        }
        return sb.toString();
    }

    @WebHandlerRegistrar
    public static void attachWebHandlers(Context context, WebHandlerManager manager) {
        manager.register("/transferlog/csv", session ->
            NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.OK, "text/csv", csv())
        );
    }
}
