package org.firstinspires.ftc.teamcode.bottwo.opmodes.auto;

import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.technototes.library.command.CommandScheduler;
import com.technototes.library.command.SequentialCommandGroup;
import com.technototes.library.command.WaitCommand;
import com.technototes.library.structure.CommandOpMode;
import com.technototes.library.util.Alliance;
import org.firstinspires.ftc.teamcode.bottwo.Hardware;
import org.firstinspires.ftc.teamcode.bottwo.Robot;
import org.firstinspires.ftc.teamcode.bottwo.commands.PedroDriver;
import org.firstinspires.ftc.teamcode.bottwo.commands.PedroPathCommand;
import org.firstinspires.ftc.teamcode.bottwo.commands.TeleCommands;
import org.firstinspires.ftc.teamcode.bottwo.commands.auto.AutoCommands;
import org.firstinspires.ftc.teamcode.bottwo.commands.driving.DrivingCommands;
import org.firstinspires.ftc.teamcode.bottwo.controls.DriverController;
import org.firstinspires.ftc.teamcode.bottwo.helpers.StartingPosition;
import org.firstinspires.ftc.teamcode.bottwo.opmodes.MainTele;
import org.firstinspires.ftc.teamcode.bottwo.pedro.meepmeep.Paths;
import org.firstinspires.ftc.teamcode.bottwo.pedro.meepmeep.Poses;

@Autonomous(name = "Synced3TipPark", preselectTeleOp = "MainTele")
@SuppressWarnings("unused")
public class Synced3TipPark extends CommandOpMode {

    public Robot robot;
    public DriverController controls;
    public Hardware hardware;
    public PedroDriver pedroDriver;
    private PanelsTelemetry panelsTelemetry;
    private Limelight3A limelight;

    @Override
    public void uponInit() {
        hardware = new Hardware(hardwareMap);
        robot = new Robot(hardware, Alliance.BLUE, StartingPosition.Net);
        Paths p = new Paths();
        TeleCommands t = new TeleCommands();
        AutoCommands a = new AutoCommands();
        panelsTelemetry = PanelsTelemetry.INSTANCE;
        robot.follower.setPose(Poses.StartPoses.getTripStart());
        CommandScheduler.scheduleForState(
            new SequentialCommandGroup(
                new PedroPathCommand(robot.follower, p.PStartToLaunch1()),
                new WaitCommand(2.3),
                a.Fire(robot),
                new PedroPathCommand(robot.follower, p.PLaunch1ToGardenPreInt()).alongWith(
                    t.Intake(robot)
                ),
                new PedroPathCommand(robot.follower, p.PGardenPreIntToGardenInt()).withTimeout(1),
                new WaitCommand(.65),
                new PedroPathCommand(robot.follower, p.PGardenIntToLaunch2()).alongWith(
                    t.Reject(robot)
                ),
                new WaitCommand(0.5),
                a.Fire(robot),
                new PedroPathCommand(robot.follower, p.PLaunch2ToSideFlowerPreInt()).alongWith(
                    t.Intake(robot),
                    t.RampDown(robot)
                ),
                new PedroPathCommand(
                    robot.follower,
                    p.PSideFlowerPreIntToSideFlowerInt()
                ).withTimeout(1),
                new WaitCommand(0.8),
                new PedroPathCommand(robot.follower, p.PSideFlowerIntToLaunch3()),
                new WaitCommand(0.5),
                a.Fire(robot),
                new PedroPathCommand(robot.follower, p.PLaunch3ToNearFlowerInt())
                    .alongWith(t.Intake(robot))
                    .withTimeout(3),
                new WaitCommand(.8),
                new PedroPathCommand(robot.follower, p.PNearFlowerIntToLaunch4()),
                new WaitCommand(0.6).alongWith(t.RampUp(robot)),
                a.Fire(robot),
                new PedroPathCommand(robot.follower, p.PLaunch4ToSweepInt()).alongWith(
                    t.Intake(robot)
                ),
                new PedroPathCommand(robot.follower, p.PSweepIntToLaunch5()),
                new WaitCommand(0.6),
                a.Fire(robot),
                new PedroPathCommand(robot.follower, p.PLaunch5ToPark()).alongWith(
                    t.IntakeStop(robot)
                ),
                t.GateClose(robot),
                t.SaveEndOfAuto(robot),
                t.SaveEndHead(robot),
                CommandScheduler::terminateOpMode
            ),
            OpModeState.RUN
        );
    }

    @Override
    public void runLoop() {
        robot.turretsubsystem.Launch();
        robot.turretsubsystem.setTurretTarget();
        robot.turretsubsystem.setHoodAutoPos();
    }
}
