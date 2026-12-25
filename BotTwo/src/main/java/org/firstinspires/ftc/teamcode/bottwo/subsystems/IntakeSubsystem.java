package org.firstinspires.ftc.teamcode.bottwo.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.technototes.library.command.CommandScheduler;
import com.technototes.library.hardware.motor.Motor;
import com.technototes.library.hardware.servo.Servo;
import com.technototes.library.logger.Log;
import com.technototes.library.logger.Loggable;
import com.technototes.library.subsystem.Subsystem;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.bottwo.Hardware;
import org.firstinspires.ftc.teamcode.bottwo.Setup;

@Configurable
public class IntakeSubsystem implements Loggable, Subsystem {

    public static double INTAKE_VELOCITY = .96;

    public static double REJECT_VELOCITY = -0.3;
    public static double TRANSFER1_HOLD_VELOCITY = 0.64;
    public static double TRANSFER2_HOLD_VELOCITY = 0;
    public static double INTAKE_FEED_VELOCITY = 0.75;
    public static double TRANSFER1_FEED_VELOCITY = 0.95;
    public static double TRANSFER2_FEED_VELOCITY = 0.96;
    public static double BLOCK_POSITION = 0.485;
    public static double REGURGITATE_VELOCITY = -0.7;

    public static double FIRE_POSITION = 0.68;
    public static double RAMP_UP_POS = 0.3;
    public static double RAMP_DOWN_POS = 0.965;

    @Log.Number(name = "transfer1 current")
    public static double transferCurrent1 = 0.0;

    @Log.Number(name = "transfer2 current")
    public static double transferCurrent2 = 0.0;

    // Reading a motor's current is a slow hub command and is only used for telemetry, so read one
    // motor each time this many ms pass, taking turns between the two.
    public static double CURRENT_READ_MS = 250;
    private final ElapsedTime currentTimer = new ElapsedTime();
    private boolean readTransfer1Next = true;

    boolean hasHardware;

    Motor<DcMotorEx> _intake;
    Motor<DcMotorEx> _transfer1, _transfer2;
    Servo _gate, _ramp;

    public IntakeSubsystem(Hardware h) {
        hasHardware = Setup.Connected.INTAKESUBSYSTEM;
        // Do stuff in here
        if (hasHardware) {
            _intake = h.intake;
            _transfer1 = h.transfer1;
            _transfer2 = h.transfer2;
            _gate = h.gate;
            _ramp = h.ramp;
            CommandScheduler.register(this);
            _intake.setDirection(DcMotorSimple.Direction.FORWARD);
            _transfer1.setDirection(DcMotorSimple.Direction.REVERSE);
            _transfer2.setDirection(DcMotorSimple.Direction.FORWARD);
        } else {
            _intake = null;
            _transfer1 = null;
            _transfer2 = null;
        }
        // Create the array to hold past current values
    }

    public void Intake() {
        setIntakePower(INTAKE_VELOCITY);
        setGatePosition(BLOCK_POSITION);
    }

    public void Feed() {
        setIntakePower(INTAKE_FEED_VELOCITY); // Javier: minus reject? does that mean ingest, or does that mean that there's a sign problem?
        setTransfer1Power(TRANSFER1_FEED_VELOCITY);
        setTransfer2Power(TRANSFER2_FEED_VELOCITY);
        setGatePosition(FIRE_POSITION);
    }

    public void Reject() {
        setIntakePower(REJECT_VELOCITY);
    }

    public void Regurgitate() {
        setIntakePower(REGURGITATE_VELOCITY);
        setTransferPower(REGURGITATE_VELOCITY);
    }

    public void Hold() {
        setTransfer1Power(TRANSFER1_HOLD_VELOCITY);
        setTransfer2Power(TRANSFER2_HOLD_VELOCITY);
        setGatePosition(BLOCK_POSITION);
        setIntakePower(REJECT_VELOCITY);
    }

    public void StopIntake() {
        setIntakePower(0);
        setTransferPower(0);
    }

    public void GateOpen() {
        setGatePosition(FIRE_POSITION);
    }

    public void GateClose() {
        setGatePosition(BLOCK_POSITION);
    }

    public void RampUp() {
        setRampPosition(RAMP_UP_POS);
    }

    public void RampDown() {
        setRampPosition(RAMP_DOWN_POS);
    }

    @Override
    public void periodic() {
        if (currentTimer.milliseconds() >= CURRENT_READ_MS) {
            currentTimer.reset();
            if (readTransfer1Next) {
                transferCurrent1 = _transfer1.getAmperage(CurrentUnit.AMPS);
            } else {
                transferCurrent2 = _transfer2.getAmperage(CurrentUnit.AMPS);
            }
            readTransfer1Next = !readTransfer1Next;
        }
        // Add an item to the array and update the index for the next update to the 'circular' array
    }

    private void setIntakePower(double power) {
        if (hasHardware) {
            _intake.setPower(power);
        }
    }

    private void setTransferPower(double power) {
        if (hasHardware) {
            _transfer1.setPower(power);
            _transfer2.setPower(power);
        }
    }

    private void setTransfer1Power(double power) {
        if (hasHardware) {
            _transfer1.setPower(power);
        }
    }

    private void setTransfer2Power(double power) {
        if (hasHardware) {
            _transfer2.setPower(power);
        }
    }

    private void setGatePosition(double pos) {
        if (hasHardware) {
            _gate.setPosition(pos);
        }
    }

    private void setRampPosition(double pos) {
        if (hasHardware) {
            _ramp.setPosition(pos);
        }
    }
}
