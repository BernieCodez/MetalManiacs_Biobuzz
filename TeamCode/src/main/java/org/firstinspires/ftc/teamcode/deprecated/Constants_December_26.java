//package org.firstinspires.ftc.teamcode.pedro;
//
//import static org.firstinspires.ftc.teamcode.Config.BACK_LEFT_WHEEL;
//import static org.firstinspires.ftc.teamcode.Config.BACK_RIGHT_WHEEL;
//import static org.firstinspires.ftc.teamcode.Config.FRONT_LEFT_WHEEL;
//import static org.firstinspires.ftc.teamcode.Config.FRONT_RIGHT_WHEEL;
//import static org.firstinspires.ftc.teamcode.Config.PINPOINT;
//
//import com.pedropathing.algorithm.Foresight;
//import com.pedropathing.algorithm.ForesightConfig;
//import com.pedropathing.controllers.Controller;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.math.Matrix;
//import com.pedropathing.math.Vector2D;
//import com.pedropathing.revhub.drivetrains.Mecanum;
//import com.pedropathing.revhub.drivetrains.MecanumConfig;
//import com.pedropathing.revhub.localizers.PinpointConfig;
//import com.pedropathing.revhub.localizers.PinpointLocalizer;
//import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
//import com.qualcomm.robotcore.hardware.HardwareMap;
//
//import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
//
//public class Constants {
//    public static Follower create(HardwareMap h) {
//
//        return new Follower(
//                new PinpointLocalizer(h, localizerConfig),
//                new Mecanum(h, drivetrainConfig),
//                new Foresight(foresightConfig)
//        );
//    }
//    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
//        c.frontLeftName.set("frontLeft");
//        c.frontRightName.set("frontRight");
//        c.backLeftName.set("backLeft");
//        c.backRightName.set("backRight");
//        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
//        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
//        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
//        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
//    });
//    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
//        c.name.set("pinpoint");
//        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
//        c.xPodOffset.set(3.2888196209284266);
//        c.yPodOffset.set(-5.26723426158034);
//        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
//        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
//        c.globalDistanceUnit.set(DistanceUnit.INCH);
//        c.offsetUnits.set(DistanceUnit.INCH);
//    });
//
//    public static ForesightConfig foresightConfig = new ForesightConfig(
//            c -> {
//                Controller primaryTranslationalForward = Controller.proportional(0.5067363950540184);
//                Controller secondaryTranslationalForward = Controller.proportional(0.18722555772660968);
//                Controller primaryTranslationalLateral = Controller.proportional(0.8439105071064976);
//                Controller secondaryTranslationalLateral = Controller.proportional(0.31180238267179716);
//
//                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
//                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));
//
//                c.coast.set(Controller.proportionalFeedforward(0.01300526265554616));
//                c.brake.set(Controller.proportionalFeedforward(0.011054473257214236));
//
//                c.headingFeedback.set(Controller.proportional(10.583205859629452));
//                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05302354960463283, 0.00637594234145471));
//
//                c.linearBrakeCoefficients.set(Matrix.diag(0.09963629253751392, 0.05603780930550278));
//                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0017410416520361488, 0.0018479563843362742));
//
//                c.maxAchievableForwardVelocity.set(75.00051786340347);
//                c.maxAchievableStrafeVelocity.set(55.02175505438536);
//                c.naturalForwardDeceleration.set(31.714690513711254);
//                c.naturalStrafeDeceleration.set(78.37272471325309);
//            }