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
    public static double TRANSFER1_FEED_VELOCITY = 0.8;
    public static double TRANSFER2_FEED_VELOCITY = 0.95;
    public static double BLOCK_POSITION = 0.485;
    public static double REGURGITATE_VELOCITY = -0.7;

    public static double FIRE_POSITION = 0.68;
    public static double RAMP_UP_POS = 0.08;
    public static double RAMP_DOWN_POS = 0.995;

    // @Log.Number(name = "transfer1 current")
    public static double transferCurrent1 = 0.0;

    // @Log.Number(name = "transfer2 current")
    public static double transferCurrent2 = 0.0;

    // @Log.Boolean(name = "Full", trueValue = "FULL", falseValue = "no")
    public static boolean full = false;

    // ---------- Sensing when we're full ----------
    // AI: While holding, transfer 1 pushes the balls against the closed gate, so it draws more current with
    // each ball. 12/30/26, corrected to 12 V: 0 to 4 balls drew about 0.8, 1.5, 1.9, 3.1 and 3.7 A.
    // Once we're full the hold turns off to save power. There is no current to sense after that, so we
    // stay "full" until the next intake, spit or launch.

    // AI: Off since 12/31/26: turning the hold off didn't save enough to be worth the loop time. While
    // this is false the transfer currents are never read and we always keep holding.
    public static boolean SENSE_TRANSFER_CURRENT = false;
    public static boolean HOLD_OFF_WHEN_FULL = true; // false = always keep holding
    public static double FULL_AMPS = 3.4; // at 12 V
    public static double FULL_AMPS_PER_VOLT = 0.17; // how much the current drops as the battery does
    public static double FULL_HYSTERESIS = 0.15; // amps below FULL_AMPS before we're not full anymore
    public static double FULL_SECONDS = 0.5; // how long it has to stay above FULL_AMPS
    public static double FULL_SMOOTHING = 0.15; // seconds to average the current over
    // AI: Ignore the current for this long after the power changes, because starting up looks like a ball
    public static double FULL_SETTLE_MS = 300;

    // AI: Reading a motor's current is a slow hub command, so don't do it every loop
    public static double TRANSFER1_READ_MS = 50;
    public static double TRANSFER2_READ_MS = 250; // only used for telemetry

    private enum Mode {
        HOLD,
        INTAKE,
        FEED,
        OTHER,
    }

    private Mode mode = Mode.OTHER;
    private Hardware hardware;
    private double transfer1Power = Double.NaN; // last power sent (NaN = nothing sent yet)
    private double smoothedAmps = Double.NaN; // NaN = start a new average
    private final ElapsedTime transfer1Timer = new ElapsedTime();
    private final ElapsedTime transfer2Timer = new ElapsedTime();
    private final ElapsedTime sincePowerChange = new ElapsedTime();
    private final ElapsedTime sinceNotFull = new ElapsedTime();
    private final ElapsedTime sinceFeedStart = new ElapsedTime();

    boolean hasHardware;

    Motor<DcMotorEx> _intake;
    Motor<DcMotorEx> _transfer1, _transfer2;
    Servo _gate, _ramp;

    public IntakeSubsystem(Hardware h) {
        hasHardware = Setup.Connected.INTAKESUBSYSTEM;
        full = false;
        if (hasHardware) {
            hardware = h;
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
    }

    public void Intake() {
        if (mode != Mode.INTAKE) {
            mode = Mode.INTAKE;
            full = false; // AI: check again, in case we lost a ball
        }
        // AI: The hold may have been turned off
        setTransfer1Power(TRANSFER1_HOLD_VELOCITY);
        setIntakePower(INTAKE_VELOCITY);
        setGatePosition(BLOCK_POSITION);
    }

    public void Feed() {
        // AI: This gets called every loop while launching, so only start the timer the first time
        if (mode != Mode.FEED) {
            mode = Mode.FEED;
            sinceFeedStart.reset();
        }
        full = false;
        setIntakePower(INTAKE_FEED_VELOCITY); // Javier: minus reject? does that mean ingest, or does that mean that there's a sign problem?
        setTransfer1Power(TRANSFER1_FEED_VELOCITY);
        setTransfer2Power(TRANSFER2_FEED_VELOCITY);
        setGatePosition(FIRE_POSITION);
    }

    // AI: How long we've been feeding balls into the launcher, or 0 if we aren't
    public double secondsFeeding() {
        return mode == Mode.FEED ? sinceFeedStart.seconds() : 0;
    }

    // AI: Are we feeding, and did it start between this many seconds ago?
    public boolean feedingBetween(double minSeconds, double maxSeconds) {
        double seconds = sinceFeedStart.seconds();
        return mode == Mode.FEED && seconds >= minSeconds && seconds < maxSeconds;
    }

    public void Reject() {
        setIntakePower(REJECT_VELOCITY);
    }

    public void Regurgitate() {
        mode = Mode.OTHER;
        full = false;
        setIntakePower(REGURGITATE_VELOCITY);
        setTransferPower(REGURGITATE_VELOCITY);
    }

    public void Hold() {
        mode = Mode.HOLD;
        setTransfer1Power(holdPower());
        setTransfer2Power(TRANSFER2_HOLD_VELOCITY);
        setGatePosition(BLOCK_POSITION);
        setIntakePower(REJECT_VELOCITY);
    }

    public void StopIntake() {
        mode = Mode.OTHER;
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
        if (!hasHardware) {
            return;
        }
        if (SENSE_TRANSFER_CURRENT && transfer2Timer.milliseconds() >= TRANSFER2_READ_MS) {
            transfer2Timer.reset();
            transferCurrent2 = _transfer2.getAmperage(CurrentUnit.AMPS);
        }
        if (SENSE_TRANSFER_CURRENT && transfer1Timer.milliseconds() >= TRANSFER1_READ_MS) {
            double dt = transfer1Timer.seconds();
            transfer1Timer.reset();
            transferCurrent1 = _transfer1.getAmperage(CurrentUnit.AMPS);
            updateFull(dt);
        }
        if (mode == Mode.HOLD) {
            // AI: Turns the hold off once we're full
            setTransfer1Power(holdPower());
        }
    }

    private double holdPower() {
        boolean turnOff = SENSE_TRANSFER_CURRENT && HOLD_OFF_WHEN_FULL && full;
        return turnOff ? 0 : TRANSFER1_HOLD_VELOCITY;
    }

    // AI: Decide whether we're full from the newest transfer 1 current, dt seconds after the last one
    private void updateFull(double dt) {
        boolean holding =
            (mode == Mode.HOLD || mode == Mode.INTAKE) && transfer1Power == TRANSFER1_HOLD_VELOCITY;
        if (!holding || sincePowerChange.milliseconds() < FULL_SETTLE_MS) {
            // AI: The current doesn't mean anything right now, so leave full as it was
            smoothedAmps = Double.NaN;
            sinceNotFull.reset();
            return;
        }
        double amps = transferCurrent1 + FULL_AMPS_PER_VOLT * (12 - hardware.voltage());
        if (Double.isNaN(smoothedAmps)) {
            smoothedAmps = amps;
        } else {
            smoothedAmps += ((amps - smoothedAmps) * dt) / (FULL_SMOOTHING + dt);
        }
        if (smoothedAmps < FULL_AMPS) {
            sinceNotFull.reset();
        }
        if (sinceNotFull.seconds() >= FULL_SECONDS) {
            full = true;
        } else if (smoothedAmps < FULL_AMPS - FULL_HYSTERESIS) {
            full = false;
        }
    }

    private void setIntakePower(double power) {
        if (hasHardware) {
            _intake.setPower(power);
        }
    }

    private void setTransferPower(double power) {
        setTransfer1Power(power);
        setTransfer2Power(power);
    }

    private void setTransfer1Power(double power) {
        if (hasHardware && power != transfer1Power) {
            _transfer1.setPower(power);
            transfer1Power = power;
            sincePowerChange.reset();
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
