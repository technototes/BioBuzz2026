package org.firstinspires.ftc.teamcode.bottwo.opmodes;

import static org.firstinspires.ftc.teamcode.bottwo.Setup.HardwareNames.AprilTag_Pipeline;
import static org.firstinspires.ftc.teamcode.bottwo.pedro.meepmeep.Paths.follower;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.technototes.library.command.Command;
import com.technototes.library.command.CommandScheduler;
import com.technototes.library.command.SequentialCommandGroup;
import com.technototes.library.logger.Log;
import com.technototes.library.logger.Loggable;
import com.technototes.library.structure.CommandOpMode;
import com.technototes.library.util.Alliance;
import com.technototes.library.util.HeadingHelper;
import org.firstinspires.ftc.teamcode.bottwo.Hardware;
import org.firstinspires.ftc.teamcode.bottwo.Robot;
import org.firstinspires.ftc.teamcode.bottwo.Setup;
import org.firstinspires.ftc.teamcode.bottwo.commands.PedroDriver;
import org.firstinspires.ftc.teamcode.bottwo.commands.TeleCommands;
import org.firstinspires.ftc.teamcode.bottwo.commands.driving.DrivingCommands;
import org.firstinspires.ftc.teamcode.bottwo.controls.DriverController;
import org.firstinspires.ftc.teamcode.bottwo.controls.OperatorController;
import org.firstinspires.ftc.teamcode.bottwo.helpers.LaunchLog;
import org.firstinspires.ftc.teamcode.bottwo.helpers.LoopTimes;
import org.firstinspires.ftc.teamcode.bottwo.helpers.StartingPosition;
import org.firstinspires.ftc.teamcode.bottwo.subsystems.TurretSubsystem;

@TeleOp(name = "MainTele")
@SuppressWarnings("unused")
public class MainTele extends CommandOpMode implements Loggable {

    public Robot robot;
    public OperatorController controlsOperator;
    public DriverController controlsDriver;
    public Hardware hardware;
    private Limelight3A limelight;
    public TelemetryManager ptel;
    public PedroDriver pd;
    public LoopTimes loopTimes = new LoopTimes();

    @Log.Number(name = "HZ")
    public double hertz = 0;

    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void uponInit() {
        hardware = new Hardware(hardwareMap);
        robot = new Robot(hardware, Alliance.RED, StartingPosition.Unspecified);
        // controlsOperator = new OperatorController(codriverGamepad, robot);
        robot.follower.setPose(new Pose(6.75, 6.75, 0)); // temporary starting pos for now
        // limelight = hardwareMap.get(Limelight3A.class, Setup.HardwareNames.LIMELIGHT);
        controlsDriver = new DriverController(driverGamepad, robot);
        if (Setup.Connected.DRIVEBASE) {
            // Just pick a starting point
            CommandScheduler.scheduleForState(
                new SequentialCommandGroup(
                    HeadingHelper.RestorePreviousPosition(robot.follower),
                    DrivingCommands.ResetGyro(controlsDriver.pedroDriver)
                ),
                OpModeState.INIT
            );
            // CommandScheduler.scheduleForState(
            //         TeleCommand aas.Intake(robot.intakeSubsystem),
            //         OpModeState.RUN
            // );
            ptel = PanelsTelemetry.INSTANCE.getTelemetry();
        }
        if (Setup.Connected.LIMELIGHTSUBSYSTEM) {
            limelight = hardware.limelight;
            limelight.setPollRateHz(100);

            telemetry.setMsTransmissionInterval(11);

            limelight.pipelineSwitch(AprilTag_Pipeline);
            CommandScheduler.register(robot.limelightSubsystem);

            /*
             * Starts polling for data.  If you neglect to call start(), getLatestResult() will return null.
             */
            limelight.start();
        }
        if (Setup.Connected.TURRETSUBSYSTEM) {
            // CommandScheduler.register(robot.launcherSubsystem);
        }
    }

    @Override
    public void uponStart() {
        robot.prepForStart();
        if (Robot.endOfAutoPose != null) {
            robot.follower.setPose(Robot.endOfAutoPose);
            robot.follower.setHeading(Robot.endHead);
        }
        TeleCommands.Hold(robot);
        LaunchLog.begin();
        TurretSubsystem.maxSpeed = 0;
    }

    @Override
    public void runLoop() {
        double ms = loopTimer.milliseconds();
        loopTimer.reset();
        hertz = hertz * 0.9 + (1000.0 / ms) * 0.1; // a way to smooth out the values slightly
        // AI: Before the target changes below
        LaunchLog.sample(hardware, robot, controlsDriver.launchButton.isPressed());
        //robot.follower.update(); // no need to call this since dt does it for us just adds i2c reads which are not great
        ptel.addData("targetvelo", TurretSubsystem.targetVelo);
        ptel.addData("currentvelo", TurretSubsystem.currentVelo);
        ptel.addData("Err", TurretSubsystem.error);
        ptel.update();
        robot.turretsubsystem.Launch();
        robot.turretsubsystem.setTurretTarget();
        robot.turretsubsystem.setHoodAutoPos();
    }

    @Override
    public void end() {
        if (Setup.Connected.LIMELIGHTSUBSYSTEM) {
            limelight.stop();
        }
    }
}
