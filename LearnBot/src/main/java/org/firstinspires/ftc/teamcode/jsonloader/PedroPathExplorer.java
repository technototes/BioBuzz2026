package org.firstinspires.ftc.teamcode.jsonloader;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.learnbot.components.PedroDrivebase;

@Utility(name = "Path Explorer")
public class PedroPathExplorer extends OpMode {

    // Mock follower to test code without an actual drivebase
    /*
  static class Follower {
    Pose cur = new Pose(0, 0, 0);
    ElapsedTime time = new ElapsedTime();
    Path following = null;
    public Follower(HardwareMap map) {}
    public boolean isBusy() { return following != null; }
    public void stop() { following = null; }
    public void manual(DrivePowers powers) {
      // TODO: Simulate driving around by moving the pose?
    }
    public Pose pose() { return cur; }
    public void setPose(Pose p) { cur = p; }
    public void follow(Path path) { time.reset(); following = path; }
    public void update() {
      if (following != null) {
        double percent = time.seconds() / 10;
        if (percent >= 1.0) {
          // After 10 seconds, we're done
          following = null;
        } else {
          // Get the pose after the fraction of 10 seconds we've passed
          cur = following.get(percent);
        }
      }
    }
  }
  */

    private static Follower getFollower(HardwareMap map) {
        // You'll need to change this to be whatever code you use to
        // create your PedroPath follower. If you want to try it without
        // a drivable robot, uncomment the Follower class above, and change
        // this line to "return new Follower();"
        return PedroDrivebase.createFollower(map);
    }

    Follower f;

    static final int Values = 0,
        Poses = 1,
        Curves = 2,
        Paths = 3;
    static final String[] menuNames = { "Value", "Pose", "Curve", "Path" };
    String status;
    boolean okay;
    String[][] pedroItems;
    // State variables, in 'level' order
    int topMenu = Values,
        nameMenu = -1,
        itemState = -1;

    // Change these 4 functions to log to Panels or FTC Dashboard if you'd like
    private void log(String h, String d) {
        telemetry.addData(h, d);
    }

    private void log(String l) {
        telemetry.addLine(l);
    }

    private void fmt(String l, Object... args) {
        log(sfmt(l, args));
    }

    private void update() {
        telemetry.update();
    }

    @Override
    public void init() {
        topMenu = Values;
        nameMenu = -1;
        itemState = -1;
        f = getFollower(hardwareMap);
        status = PedroViz.LoadJSON(hardwareMap);
        okay = PedroViz.Loaded();
        if (okay) {
            pedroItems = new String[4][];
            log("PV Loaded:", status);
            pedroItems[0] = PedroViz.getValueNames()
                .stream()
                .sorted(String.CASE_INSENSITIVE_ORDER)
                .toArray(String[]::new);
            pedroItems[1] = PedroViz.getPoseNames()
                .stream()
                .sorted(String.CASE_INSENSITIVE_ORDER)
                .toArray(String[]::new);
            pedroItems[2] = PedroViz.getCurveNames()
                .stream()
                .sorted(String.CASE_INSENSITIVE_ORDER)
                .toArray(String[]::new);
            pedroItems[3] = PedroViz.getPathNames()
                .stream()
                .sorted(String.CASE_INSENSITIVE_ORDER)
                .toArray(String[]::new);
            fmt(
                "Names loaded: %d %d %d %d",
                pedroItems[0].length,
                pedroItems[1].length,
                pedroItems[2].length,
                pedroItems[3].length
            );
        } else {
            log("PV Error", status);
        }
        update();
    }

    @Override
    public void loop() {
        if (!okay) {
            log("PV Error:", status);
            update();
            return;
        }
        f.update();
        Pose p = f.pose();
        // Okay, now let's display options
        log("CurPose", poseString(p));
        if (f.following()) {
            // We're path-following: Just listen for an "abort" button on the game pad
            itemState = -1;
            log(status);
            log("Press A/B/X/Y to abort");
            if (check()) {
                f.stop();
                f.manual();
            }
            update();
            return;
        }
        // When not following a path, allow manual drive
        f.manual(
            ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                f.pose().heading()
            )
        );
        // Zero heading with the 'options' button
        if (gamepad1.optionsWasPressed()) {
            f.setPose(new Pose(p.x(), p.y(), 0));
        }
        log("=====================================");
        log("= DPad navigation (right->select, left->back) =");
        log("=====================================");
        // itemState indicates that an item has been selected, so we're doing something
        // specific to that item
        if (itemState >= 0) {
            String name = pedroItems[topMenu][nameMenu];
            switch (topMenu) {
                case Values:
                    // Just display the selected value
                    fmt("Value %s: %1.3f", name, PedroViz.getValue(name));
                    break;
                case Poses:
                    // Display the selected value, and allow the bot to be set to that location
                    Pose selPose = PedroViz.getPose(pedroItems[topMenu][nameMenu]);
                    fmt("Pose %s: %s", name, poseString(selPose));
                    log("Press A/B/X/Y to set bot pose");
                    if (check()) {
                        f.setPose(selPose);
                    }
                    break;
                case Curves:
                case Paths:
                    // Curves & paths:
                    // Allow the user to set the current bot position to the start of the path,
                    // and potentially start the path (with or without the position set to the path
                    // pose
                    Path path =
                        topMenu == Curves ? PedroViz.getCurve(name) : PedroViz.getPath(name);
                    status = sfmt("Following %s %s", topMenu == Paths ? "path" : "curve", name);
                    if (path != null) {
                        fmt("Start Pose %s: %s", name, poseString(path.get(0)));
                        log("Press A/B/X/Y button to set bot pose");
                        log("Press Right to set pose & start path");
                        log("Press L/R bumper to start path");
                        if (check()) {
                            f.setPose(path.get(0));
                        } else if (right()) {
                            f.setPose(path.get(0));
                            f.follow(path);
                        } else if (bump()) {
                            f.follow(path);
                        }
                    }
            }
            if (left()) {
                itemState = -1;
            }
        } else if (nameMenu >= 0) {
            displayRange(sfmt("Select a %s", menuNames[topMenu]), pedroItems[topMenu], nameMenu);
            int len = pedroItems[topMenu].length;
            if (up()) {
                nameMenu = (nameMenu + len - 1) % pedroItems[topMenu].length;
            } else if (down()) {
                nameMenu = (nameMenu + 1) % pedroItems[topMenu].length;
            } else if (left()) {
                nameMenu = -1;
            } else if (right()) {
                itemState = 0;
            }
        } else {
            displayRange("Select Item Type", menuNames, topMenu);
            if (up()) {
                topMenu = (topMenu + menuNames.length - 1) % menuNames.length;
            } else if (down()) {
                topMenu = (topMenu + 1) % menuNames.length;
            } else if (right()) {
                nameMenu = 0;
            }
        }
        update();
    }

    @Override
    public void stop() {
        f.manual();
        f.manual(0, 0, 0);
    }

    private void displayRange(String header, String[] items, int sel) {
        log(header);
        if (items.length == 0) {
            log("<No items in this list>");
            return;
        }
        int min = Math.max(0, sel - 2);
        int max = Math.min(items.length - 1, sel + 2);
        min = Math.min(min, Math.max(0, max - 4));
        max = Math.max(max, Math.min(items.length - 1, min + 4));
        for (int i = min; i <= max; i++) {
            if (i == sel) {
                fmt(">>>%s<<<", items[i]);
            } else {
                fmt("       %s", items[i]);
            }
        }
    }

    private String poseString(Pose p) {
        if (p == null) {
            return "<null>";
        }
        return sfmt("(%1.1f, %1.1f @ %1.1f)", p.x(), p.y(), Math.toDegrees(p.heading()));
    }

    private boolean check(Gamepad g) {
        return g.xWasPressed() || g.yWasPressed() || g.aWasPressed() || g.bWasPressed();
    }

    private boolean check() {
        return check(gamepad2) || check(gamepad1);
    }

    private boolean up() {
        return gamepad2.dpadUpWasPressed() || gamepad1.dpadUpWasPressed();
    }

    private boolean down() {
        return gamepad2.dpadDownWasPressed() || gamepad1.dpadDownWasPressed();
    }

    private boolean left() {
        return gamepad2.dpadLeftWasPressed() || gamepad1.dpadLeftWasPressed();
    }

    private boolean right() {
        return gamepad2.dpadRightWasPressed() || gamepad1.dpadRightWasPressed();
    }

    private boolean lbump() {
        return gamepad2.leftBumperWasPressed() || gamepad1.leftBumperWasPressed();
    }

    private boolean rbump() {
        return gamepad2.rightBumperWasPressed() || gamepad1.rightBumperWasPressed();
    }

    private boolean bump() {
        return lbump() || rbump();
    }

    private static String sfmt(String fmt, Object... args) {
        return String.format(Locale.ENGLISH, fmt, args);
    }
}
