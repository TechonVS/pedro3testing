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

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(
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
                c.xPodOffset.set(-9.49301136);
                c.yPodOffset.set(2.721003331);
                c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
                c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);


            }
    );

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.41530285558815083);
                Controller secondaryTranslationalForward = Controller.proportional(0.15344330804314224);
                Controller primaryTranslationalLateral = Controller.proportional(0.6698778710467861);
                Controller secondaryTranslationalLateral = Controller.proportional(0.24750197388541387);


                c.forwardTranslational.set(Controller.piecewise(primaryTranslationalForward).put(2.5, secondaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(primaryTranslationalLateral).put(2.5, secondaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.0105).plus(Controller.staticFeedforward(0.015)));
                c.brake.set(Controller.proportionalFeedforward(0.005));

                c.headingFeedback.set(Controller.proportional(6.0808));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0855, 0.0038));
                //linear: 0.0855, quadratic 0.0038
                c.linearBrakeCoefficients.set(Matrix.diag(0.1323, 0.0502));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0015, 0.0023));
                c.maxAchievableForwardVelocity.set(69.3391);
                c.maxAchievableStrafeVelocity.set(53.4156);
                c.naturalForwardDeceleration.set(83.5806);
                c.naturalStrafeDeceleration.set(68.7647);
            }
    );


    public static Follower create(HardwareMap h) {
        return new Follower(new PinpointLocalizer(h, localizerConfig), new Mecanum(h, drivetrainConfig), new Foresight(foresightConfig));
    }
}