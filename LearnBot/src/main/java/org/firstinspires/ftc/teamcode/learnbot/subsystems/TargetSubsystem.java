package org.firstinspires.ftc.teamcode.learnbot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.technototes.library.command.CommandScheduler;
import com.technototes.library.logger.Log;
import com.technototes.library.logger.Loggable;
import com.technototes.library.subsystem.Subsystem;
import com.technototes.library.subsystem.TargetAcquisition;
import java.util.List;
import java.util.Locale;

@Configurable
public class TargetSubsystem implements Subsystem, Loggable, TargetAcquisition {

    public static class Config {

        public static CameraOrientation CAMERA_ORIENTATION = CameraOrientation.USB_UP;
        public static double CAMERA_TILT_DEGREES = 14.0;
        public static double VISION_TARGET_SIZE = 10;
        public static double VISION_FORWARD_GAIN = .1;
    }

    public enum CameraOrientation {
        USB_BOT_LEFT, // This is 'normal'
        USB_UP,
        USB_BOT_RIGHT, // This is upside down
        USB_DOWN,
    }

    public enum Pipeline {
        GREEN_COLOR,
        APRIL_TAG,
        PURPLE_COLOR,
        UNKNOWN,
    }

    @Log(name = "Viz")
    public static String status = "";

    public Limelight3A limelight;
    private LLResult result;
    private int totalSeen = 0;
    private TargetInfo rotatedResult;

    // Currently, the camera orientation is:
    // USB port up, with a 14 degree upward tilt

    public static class TargetInfo {

        public double x;
        public double y;
        public double a;

        private void setXY(double obsX, double obsY) {
            // Translate based on Camera Orientation
            switch (Config.CAMERA_ORIENTATION) {
                case USB_BOT_LEFT:
                    this.x = obsX;
                    this.y = obsY - Config.CAMERA_TILT_DEGREES;
                    break;
                case USB_UP:
                    this.x = -obsY;
                    this.y = obsX - Config.CAMERA_TILT_DEGREES;
                    break;
                case USB_BOT_RIGHT:
                    this.x = -obsX;
                    this.y = -obsY + Config.CAMERA_TILT_DEGREES;
                    break;
                case USB_DOWN:
                    this.x = obsY;
                    this.y = -obsX + Config.CAMERA_TILT_DEGREES;
                    break;
            }
        }

        public TargetInfo(LLResultTypes.FiducialResult fr) {
            this.a = fr.getTargetArea();
            setXY(fr.getTargetXDegrees(), fr.getTargetYDegrees());
        }

        public TargetInfo(LLResult result) {
            this.a = result.getTa();
            setXY(result.getTx(), result.getTy());
        }
    }

    public TargetSubsystem(Limelight3A ll) {
        limelight = ll;
        limelight.start();
        // I just start it with the AprilTag pipeline, I guess...
        setPipeline(Pipeline.APRIL_TAG);
        result = null;
        CommandScheduler.register(this);
    }

    public void setPipeline(Pipeline targetPipeline) {
        limelight.pipelineSwitch(targetPipeline.ordinal());
    }

    public Pipeline getCurrentPipeline() {
        switch (limelight.getLatestResult().getPipelineIndex()) {
            case 0:
                return Pipeline.GREEN_COLOR;
            case 1:
                return Pipeline.APRIL_TAG;
            case 2:
                return Pipeline.PURPLE_COLOR;
            default:
                return Pipeline.UNKNOWN;
        }
    }

    public TargetInfo getCurResult() {
        rotatedResult = null;
        if (limelight == null) {
            return null;
        }
        // TODO: Filter to a specific target (using getFiducialResults, IIRC)
        result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return null;
        }
        List<LLResultTypes.FiducialResult> results = result.getFiducialResults();
        totalSeen = 0;
        for (LLResultTypes.FiducialResult f : results) {
            if (f.getFiducialId() >= 30 && f.getFiducialId() <= 45) {
                rotatedResult = new TargetInfo(f);
                totalSeen++;
            }
        }
        return rotatedResult;
    }

    @Override
    public double getDistance() {
        TargetInfo ti = getCurResult();
        if (ti == null) return -1;
        // TODO: This isn't right, but it's what was there before
        return (Config.VISION_TARGET_SIZE - ti.a) * Config.VISION_FORWARD_GAIN;
    }

    @Override
    public double getHorizontalPosition() {
        TargetInfo ti = getCurResult();
        if (ti == null) return Double.NaN;
        return ti.x;
    }

    @Override
    public double getVerticalPosition() {
        TargetInfo ti = getCurResult();
        if (ti == null) return Double.NaN;
        return ti.y;
    }

    // TODO: Could add some sort of diagnostics to the periodic function
    @Override
    public void periodic() {
        if (result != null && rotatedResult != null) {
            status = resString() + "\n" + statString();
        } else {
            status = statString();
        }
    }

    private String resString() {
        return String.format(
            Locale.ENGLISH,
            "X:%.1f(%.1f), Y:%.1f(%.1f), A:%.2f (#%d)",
            rotatedResult.x,
            result.getTx(),
            rotatedResult.y,
            result.getTy(),
            result.getTa(),
            totalSeen
        );
    }

    private String statString() {
        LLStatus lls = limelight.getStatus();
        return String.format(
            Locale.ENGLISH,
            "Y: %.2f, N: %s, C: %d, I: %d, T: %s",
            lls.getFinalYaw(),
            lls.getName(),
            lls.getPipeImgCount(),
            lls.getPipelineIndex(),
            lls.getPipelineType()
        );
    }
}
