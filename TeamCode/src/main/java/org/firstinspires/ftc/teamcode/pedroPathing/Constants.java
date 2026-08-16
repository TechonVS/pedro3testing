package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.OctoQuadConfig;
import com.pedropathing.revhub.localizers.Pinpoint;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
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
                Controller largeTranslationalForward = Controller.pid(0.019,0,0).plus(Controller.staticFeedforward(0.0119));
                Controller smallTranslationalForward = Controller.pid(0.0126,0,0);
                Controller smallTranslationalLateral = Controller.pid(0.0381,0,0).plus(Controller.staticFeedforward(0.0005));
                Controller largeTranslationalLateral = Controller.pid(0.0266,0,0).plus(Controller.staticFeedforward(0.01));
                c.forwardTranslationalController.set(Controller.piecewise(
                        Controller.staticFeedforward(0)
                ).put(0.5, smallTranslationalForward).put(2.5, largeTranslationalForward));
                c.lateralTranslationalController.set(Controller.piecewise(Controller.staticFeedforward(0)).put(0.5, smallTranslationalLateral).put(2.5, largeTranslationalLateral));
                c.linearBrakeCoefficients.set(Matrix.diag(0.09862195851130677, 0.09862195851130677));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0018122004959482967, 0.0018122004959482967));
                c.maxAchievableForwardVelocity.set(82.98255);
                c.maxAchievableStrafeVelocity.set(66.6340731);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(new Pinpoint(h, localizerConfig), new Mecanum(h, driveConfig), new Foresight(foresightConfig));
    }
}
