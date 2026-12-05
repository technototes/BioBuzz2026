package org.firstinspires.ftc.teamcode.sixteen750.pedro.meepmeep;

import static com.pedropathing.api.Paths.*;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.Line;
import com.pedropathing.paths.curves.bezier.BezierCurve;
import com.pedropathing.paths.interpolator.Interpolator;

@Configurable
public class Paths {

    Poses.StartPoses sp = new Poses.StartPoses();

    public static Follower follower;
    public Path Launch1ToGardenPreInt;
    public Path GardenPreIntToGardenInt;
    public Path GardenIntToLaunch2;
    public Path Launch2ToPark;
    Poses.Push1TipParkPoses p = new Poses.Push1TipParkPoses();

    public Path StartToPartnerPark() {
        return line(sp.Start, p.PartnerPark).constant(p.PartnerParkHead);
    }

    public Path PartnerParkToLaunch1() {
        return line(p.PartnerPark, p.Launch1).constant(p.Launch1Head);
    }

    public Path Launch1ToGardenPreInt() {
        return line(p.Launch1, p.GardenPreInt).constant(p.GardenIntHead);
    }

    public Path GardenPreIntToGardenInt() {
        return line(p.GardenPreInt, p.GardenInt).constant(p.GardenIntHead);
    }

    public Path GardenIntToLaunch2() {
        return curve(p.GardenInt, p.Launch2Ctrl1, p.Launch2Ctrl2, p.Launch2).constant(
            p.Launch2Head
        );
    }

    public Path GardenIntToLaunch1() {
        return line(p.GardenInt, p.Launch1).constant(p.Launch1Head);
    }

    public Path Launch2ToParkL() {
        return line(p.Launch2, p.ParkL).constant(p.ParkHeadL);
    }

    public Path Launch1ToParkR() {
        return curve(p.Launch1, p.ParkRCtrl, p.ParkR).constant(p.ParkHeadR);
    }

    Poses.Solo1TipParkPoses p1 = new Poses.Solo1TipParkPoses();

    public Path SStartToLaunch() {
        return line(sp.SideStart, p1.Launch).constant(p1.LaunchHead);
    }

    public Path SLaunchToGardenPreInt() {
        return line(p1.Launch, p1.GardenPreInt).constant(p1.GardenIntHead);
    }

    public Path SGardenPreIntToGardenInt() {
        return line(p1.GardenPreInt, p1.GardenInt).constant(p1.GardenIntHead);
    }

    public Path SGardenIntToLaunch() {
        return line(p1.GardenInt, p1.Launch).constant(p1.LaunchHead);
    }

    public Path SLaunchToPark() {
        return curve(p1.Launch, p1.ParkCtrl, p1.Park).constant(p1.ParkHead);
    }

    Poses.Park2TipPoses p2 = new Poses.Park2TipPoses();

    public Path DStartToPartnerPark() {
        return line(sp.Start, p2.PartnerPark).constant(p2.PartnerParkHead);
    }

    public Path DStartToLaunch1() {
        return line(sp.Start, p2.Launch1).linear(p2.PartnerParkHead, p2.Launch1Head);
    }

    public Path DPartnerParkToLaunch1() {
        return line(p2.PartnerPark, p2.Launch1).linear(p2.PartnerParkHead, p2.Launch1Head);
    }

    public Path DLaunch1ToGardenPreInt() {
        return line(p2.Launch1, p2.GardenPreInt).linear(p2.Launch1Head, p2.GardenIntHead);
    }

    public Path DGardenPreIntToGardenInt() {
        return line(p2.GardenPreInt, p2.GardenInt).constant(p2.GardenIntHead);
    }

    public Path DGardenIntToLaunch2() {
        return line(p2.GardenInt, p2.Launch2).linear(p2.GardenIntHead, p2.Launch2Head);
    }

    public Path DLaunch2ToNearFlowerPreInt() {
        return curve(
            p2.Launch2,
            p2.NearFlowerPreIntCtrl1,
            p2.NearFlowerPreInt
        ).linear(p2.Launch2Head, p2.NearFlowerIntHead);
    }

    public Path DLaunch3ToNearFlowerPreInt() {
        return curve(
            p2.Launch3,
            p2.NearFlowerPreIntCtrl1,
            p2.NearFlowerPreInt
        ).tangent();
    }

    public Path DNearFlowerPreIntToNearFlowerInt() {
        return line(p2.NearFlowerPreInt, p2.NearFlowerInt).constant(p2.NearFlowerIntHead);
    }

    public Path DNearFlowerIntToLaunch3() {
        return curve(
            p2.NearFlowerInt,
            p2.Launch3Ctrl1,
            p2.Launch3Ctrl2,
            p2.Launch3
        ).reverseTangent();
    }

    public Path DLaunch3ToSideFlowerPreInt() {
        return line(p2.Launch3, p2.SideFlowerPreInt).constant(p2.SideFlowerIntHead);
    }

    public Path DSideFlowerPreIntToSideFlowerInt() {
        return line(p2.SideFlowerPreInt, p2.SideFlowerInt).constant(p2.SideFlowerIntHead);
    }

    public Path DSideFlowerIntToLaunch3() {
        return line(p2.SideFlowerInt, p2.Launch3).linear(p2.SideFlowerIntHead, p2.MidParkHead);
    }

    public Path DLaunch3ToSidePark() {
        return line(p2.Launch3, p2.SidePark).constant(p2.SideParkHead);
    }

    public Path DLaunch3ToMidPark() {
        return line(p2.Launch3, p2.MidPark).constant(p2.MidParkHead);
    }

    Poses.Synced3TipParkPose p3 = new Poses.Synced3TipParkPose();

    public Path PStartToLaunch1() {
        return line(sp.TripStart, p3.Launch1).constant(p3.Launch1Head);
    }

    public Path PLaunch1ToGardenPreInt() {
        return line(p3.Launch1, p3.GardenPreInt).linear(p3.Launch1Head, p3.GardenIntHead);
    }

    public Path PGardenPreIntToGardenInt() {
        return line(p3.GardenPreInt, p3.GardenInt).constant(p3.GardenIntHead);
    }

    public Path PGardenIntToLaunch2() {
        return line(p3.GardenInt, p3.Launch2).linear(p3.GardenIntHead, p3.Launch2Head);
    }

    public Path PLaunch2ToSideFlowerPreInt() {
        return line(p3.Launch2, p3.SideFlowerPreInt).constant(p3.SideFlowerIntHead);
    }

    public Path PSideFlowerPreIntToSideFlowerInt() {
        return line(p3.SideFlowerPreInt, p3.SideFlowerInt).constant(p3.SideFlowerIntHead);
    }

    public Path PSideFlowerIntToLaunch3() {
        return line(p3.SideFlowerInt, p3.Launch3).constant(p3.Launch3Head);
    }
    public Path PLaunch3ToNearFlowerInt() {
        return curve(
                p3.Launch3,
                p3.NearFlowerIntCtrl1,
                p3.NearFlowerIntCtrl2,
                p3.NearFlowerInt
        ).constant(p3.NearFlowerIntHead);
    }
    public Path PNearFlowerIntToLaunch4() {
        return curve(
                p3.NearFlowerInt,
                p3.Launch4Ctrl,
                p3.Launch4
        ).linear(p3.NearFlowerIntHead, p3.Launch4Head);
    }

    public Path PLaunch4ToSweepInt() {
        return curve(
            p3.Launch4,
            p3.SweepIntCtrl1,
            p3.SweepIntCtrl2,
            p3.SweepInt
        ).tangent();
    }
    public Path PSweepIntToLaunch5() {
        return curve(
                p3.SweepInt,
                p3.Launch5Ctrl,
                p3.Launch5
        ).reverseTangent();
    }
    public Path PLaunch5ToPark() {
        return curve(
                p3.Launch5,
                p3.ParkCtrl,
                p3.Park
        ).linear(p3.Launch5Head, p3.ParkHead);
    }
}
