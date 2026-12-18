package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.helpers.Storage;

public class Constants
{
    //private enum RobotType {THB, BIOBUZZ};
    //private static RobotType robotType = RobotType.THB;
    //private static RobotType robotType = RobotType.BIOBUZZ;

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c ->
    {
        c.frontLeftName.set("leftFront");
        c.frontRightName.set("rightFront");
        c.backLeftName.set("leftBack");
        c.backRightName.set("rightBack");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
       // c.manualBrakeMode.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c ->
    {
        switch (Storage.robotType)
        {
            case THB:
                c.name.set("pinpoint");
                c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
                c.globalDistanceUnit.set(DistanceUnit.INCH);
                c.offsetUnits.set(DistanceUnit.INCH);
                c.xPodOffset.set(3.6073195089505417);
                c.yPodOffset.set(-0.40655665510282746);
                c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
                c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
                break;
            case BIOBUZZ:
                c.name.set("pinpoint");
                c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
                c.globalDistanceUnit.set(DistanceUnit.INCH);
                c.offsetUnits.set(DistanceUnit.INCH);
                c.xPodOffset.set(-4.764);
                c.yPodOffset.set(0.0);
                c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
                c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
                break;
        }
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(c ->
    {
        Controller primaryTranslationalForward = null;
        Controller secondaryTranslationalForward = null;
        Controller primaryTranslationalLateral = null;
        Controller secondaryTranslationalLateral = null;

        switch(Storage.robotType)
        {
            case THB:
                primaryTranslationalForward = Controller.proportional(0.25567085900109343);
                secondaryTranslationalForward = Controller.proportional(0.0944635507497312);
                primaryTranslationalLateral = Controller.proportional(0.42448354707841146);
                secondaryTranslationalLateral = Controller.proportional(0.15683532823619895);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.018764308686166842));
                c.brake.set(Controller.proportionalFeedforward(0.015949662383241817));

                c.headingFeedback.set(Controller.proportional(3.4302330774549414));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03698639729635312, 0.00898799617770701));

                c.linearBrakeCoefficients.set(Matrix.diag(0.07005879782443614, 0.02871685378136638));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0020741553961033856, 0.0023681503713382456));

                c.maxAchievableForwardVelocity.set(58.173013546358526);
                c.maxAchievableStrafeVelocity.set(45.923740812778924);
                c.naturalForwardDeceleration.set(36.100989099774836);
                c.naturalStrafeDeceleration.set(61.303598877959956);
                break;
            case BIOBUZZ:
                primaryTranslationalForward = Controller.proportional(0.22561124756719506);
                secondaryTranslationalForward = Controller.proportional(0.08335732753251615);
                primaryTranslationalLateral = Controller.proportional(0.46510698794740735);
                secondaryTranslationalLateral = Controller.proportional(0.17184460415896138);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01276175133132181));
                c.brake.set(Controller.proportionalFeedforward(0.010847488631623539));

                c.headingFeedback.set(Controller.proportional(3.468289133331008));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.043117816506405025, 0.006568516534418942));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0702453136876635, 0.04516757001861416));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014024301697651994, 0.001918359124871801));

                c.maxAchievableForwardVelocity.set(77.91468095388127);
                c.maxAchievableStrafeVelocity.set(62.9297095084615);
                c.naturalForwardDeceleration.set(31.878499955019706);
                c.naturalStrafeDeceleration.set(63.84471580834896);
                break;
        }
    });

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}