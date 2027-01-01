package org.firstinspires.ftc.teamcode.bottwo;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.OctoQuadConfig;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class PedroConstants {

    public static Follower create(HardwareMap h, Localizer localizer) {
        return new Follower(
            localizer,
            new Mecanum(h, drivetrainConfig),
            new Foresight(foresightConfig)
        );
    }

    // TODO: Run the tuners on the bot, fill these it with the results:
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("fl");
        c.frontRightName.set("fr");
        c.backLeftName.set("rl");
        c.backRightName.set("rr");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
        // Skip drive motor writes smaller than this. Each write costs a few ms of loop time.
        c.powerThreshold.set(0.04);
    });
    // all this octoquad stuff is prob wrong cause one of the odo pods was dead
    public static OctoQuadConfig localizerConfig = new OctoQuadConfig(c -> {
        c.name.set("octoquad");
        c.xPodPort.set(2);
        c.yPodPort.set(1);
        c.ticksPerUnit.set(505.316944406); //487.875);
        c.xPodOffset.set(-3.382); // from cad but i trust it more
        c.yPodOffset.set(1.975); // from cad but i trust it more
        c.xPodDirection.set(OctoQuad.EncoderDirection.REVERSE);
        c.yPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
        c.i2cRecoveryMode.set(OctoQuad.I2cRecoveryMode.MODE_1_PERIPH_RST_ON_FRAME_ERR);
        c.headingScalar.set(1.01421);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryTranslationalForward = Controller.proportional(0.2740263721105023);
        Controller secondaryTranslationalForward = Controller.proportional(0.10124542237531442);
        Controller primaryTranslationalLateral = Controller.proportional(0.346771270888867);
        Controller secondaryTranslationalLateral = Controller.proportional(0.1281227186944257);

        c.forwardTranslational.set(
            Controller.piecewise(secondaryTranslationalForward).put(
                2.5,
                primaryTranslationalForward
            )
        );
        c.strafeTranslational.set(
            Controller.piecewise(secondaryTranslationalLateral).put(
                2.5,
                primaryTranslationalLateral
            )
        );

        c.coast.set(Controller.proportionalFeedforward(0.009399045750599239));
        c.brake.set(Controller.proportionalFeedforward(0.007989188888009353));

        c.headingFeedback.set(Controller.proportional(4.196520343835574));
        c.headingBrakeCoefficients.set(
            Vector2D.cartesian(0.061505220531083794, 0.005007924534524443)
        );

        c.linearBrakeCoefficients.set(Matrix.diag(0.14928897529018034, 0.0850671308219689));
        c.quadraticBrakeCoefficients.set(Matrix.diag(8.112190568424937E-4, 0.001495709134347198));

        c.maxAchievableForwardVelocity.set(97.53353335302175);
        c.maxAchievableStrafeVelocity.set(80.06756371163208);
        c.naturalForwardDeceleration.set(26.886158671817704);
        c.naturalStrafeDeceleration.set(61.69382899346542);
    });
    /*  public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryTranslationalForward = Controller.proportional(0.28921569321161206);
        Controller secondaryTranslationalForward = Controller.proportional(0.10685747065603969);
        Controller primaryTranslationalLateral = Controller.proportional(0.419135079202836);
        Controller secondaryTranslationalLateral = Controller.proportional(0.1548592122698675);

        c.forwardTranslational.set(
            Controller.piecewise(secondaryTranslationalForward).put(
                2.5,
                primaryTranslationalForward
            )
        );
        c.strafeTranslational.set(
            Controller.piecewise(secondaryTranslationalLateral).put(
                2.5,
                primaryTranslationalLateral
            )
        );

        c.coast.set(Controller.proportionalFeedforward(0.010792164887014842));
        c.brake.set(Controller.proportionalFeedforward(0.009173340153962616));

        c.headingFeedback.set(Controller.proportional(1.8483533707845325));
        c.headingBrakeCoefficients.set(
            Vector2D.cartesian(0.042727007558152924, 0.0027955105757081437)
        );

        c.linearBrakeCoefficients.set(Matrix.diag(0.0764604129327956, 0.04808161569969401));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0016059410924037809, 0.0018977023632466199));

        c.maxAchievableForwardVelocity.set(89.2980201790953);
        c.maxAchievableStrafeVelocity.set(73.09254179785334);
        c.naturalForwardDeceleration.set(35.97919628362501);
        c.naturalStrafeDeceleration.set(65.42587076498502);
    });*/
}
