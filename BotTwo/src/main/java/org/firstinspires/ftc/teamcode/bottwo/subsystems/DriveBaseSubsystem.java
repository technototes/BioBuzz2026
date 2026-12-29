package org.firstinspires.ftc.teamcode.bottwo.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.technototes.library.command.CommandScheduler;
import com.technototes.library.logger.Log;
import com.technototes.library.logger.Loggable;
import com.technototes.library.subsystem.Subsystem;
import org.firstinspires.ftc.teamcode.bottwo.Hardware;
import org.firstinspires.ftc.teamcode.bottwo.PedroConstants;
import org.firstinspires.ftc.teamcode.bottwo.Robot;
import org.firstinspires.ftc.teamcode.bottwo.helpers.LoopTimes;

@Configurable
public class DriveBaseSubsystem implements Subsystem {

    public Follower follower;

    public DriveBaseSubsystem(Follower follower) {
        this.follower = follower;
        CommandScheduler.register(this);
    }

    @Override
    public void periodic() {
        long start = System.nanoTime();
        this.follower.update();
        LoopTimes.drive = LoopTimes.average(LoopTimes.drive, start);
    }
}
