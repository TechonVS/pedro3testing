package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.algorithm.ForesightV2;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.OctoQuadConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
@Configurable
public class Constants {
    public static double LARGE_FORWARD_TRANSLATIONAL_kP = 0.385;
    public static double SMALL_FORWARD_TRANSLATIONAL_kP = 0.415;
    public static double LARGE_STRAFE_TRANSLATIONAL_kP = 0.385;
    public static double SMALL_STRAFE_TRANSLATIONAL_kP = 0.415;
    public static MecanumConfig driveConfig = new MecanumConfig(
            c -> {
                c.frontLeftName.set("front_left");
                c.backLeftName.set("back_left");
                c.frontRightName.set("front_right");
                c.backRightName.set("back_right");
                c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
                c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
                c.manualBrakeMode.set(true);
            }
    );

    public static PinpointConfig localizerConfig = new PinpointConfig(
            c -> {
                c.name.set("pinpoint");
                c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
                c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
                //c.xPodOffset.set(-6.74818);
                //c.yPodOffset.set(1.33282);
                c.xPodOffset.set(-9.49301136);
                c.yPodOffset.set(2.721003331);
                c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            }
    );
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                c.brakeController.set(Controller.pid(0.2,0,0));
                c.headingController.set(Controller.piecewise(
                        Controller.pid(1.2901, 0, 0.1731)
                ).put(
                        Math.PI / 20,
                        Controller.pid(2.9028, 0, 0.3304)
                ));
                c.headingFeedforward.set(Controller.dynamicFeedforward(0.1416));
                Controller largeTranslationalForward = Controller.pid(LARGE_FORWARD_TRANSLATIONAL_kP,0,0).plus(Controller.staticFeedforward(0.0119));
                Controller smallTranslationalForward = Controller.pid(SMALL_FORWARD_TRANSLATIONAL_kP,0,0);
                Controller smallTranslationalLateral = Controller.pid(SMALL_STRAFE_TRANSLATIONAL_kP,0,0).plus(Controller.staticFeedforward(0.0005));
                Controller largeTranslationalLateral = Controller.pid(LARGE_STRAFE_TRANSLATIONAL_kP,0,0).plus(Controller.staticFeedforward(0.01));
                c.forwardTranslationalController.set(Controller.piecewise(smallTranslationalForward).put(2.5, largeTranslationalForward));
                c.lateralTranslationalController.set(Controller.piecewise(smallTranslationalLateral).put(2.5, largeTranslationalLateral));
                //c.forwardTranslationalController.set(largeTranslationalForward);
                //c.lateralTranslationalController.set(largeTranslationalLateral);
                // forward linear: 0.1323, quadratic: 0.0015
                //lateral, linear: 0.0502, quadratic: 0.0023
                c.linearBrakeCoefficients.set(Matrix.diag(0.1323, 0.0502));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0015, 0.0023));
                c.maxAchievableForwardVelocity.set(69.3391);
                c.maxAchievableStrafeVelocity.set(53.4156);
                c.naturalForwardDeceleration.set(83.5806);
                c.naturalStrafeDeceleration.set(68.7647);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(new PinpointLocalizer(h, localizerConfig), new Mecanum(h, driveConfig), new ForesightV2(foresightConfig));
    }
}
