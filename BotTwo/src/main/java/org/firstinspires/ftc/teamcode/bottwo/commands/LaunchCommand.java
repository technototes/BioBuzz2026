package org.firstinspires.ftc.teamcode.bottwo.commands;

import com.technototes.library.command.Command;
import java.util.function.BooleanSupplier;
import org.firstinspires.ftc.teamcode.bottwo.Robot;

/** very much ai
/**
 * Feeds balls into the launcher while the launch button is held, but waits for the launcher to get up
 * to speed first. Once it starts feeding it doesn't stop until the button is released, because every
 * ball slows the launcher down.
 */
public class LaunchCommand implements Command {

    private final Robot robot;
    private final BooleanSupplier pressed;
    private boolean feeding;

    public LaunchCommand(Robot r, BooleanSupplier launchPressed) {
        robot = r;
        pressed = launchPressed;
    }

    @Override
    public void initialize() {
        feeding = false;
    }

    @Override
    public void execute() {
        // Never feed after the button is released, or it could undo the Hold that stops the balls
        if (!pressed.getAsBoolean()) {
            return;
        }
        if (robot.turretsubsystem.isReadyToLaunch()) {
            feeding = true;
        }
        if (feeding) {
            robot.intakeSubsystem.Feed();
        }
    }

    @Override
    public boolean isFinished() {
        return !pressed.getAsBoolean();
    }
}
