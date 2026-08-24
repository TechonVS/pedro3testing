package org.firstinspires.ftc.teamcode.pedroPathing.tests;

import static com.pedropathing.api.Paths.line;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.Arrays;

@TeleOp(group = "4")
public class HoldTest extends OpMode {
    public static double DISTANCE = 0;
    public double loops = 0,
            lastLoop = 0,
            loopTime = 0;
    private Path line1, line2;
    private boolean forward;
    private Follower follower;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(72, 72, 0));
    }

    @Override
    public void start() {
        follower.hold(new Pose(72, 72, 0));
    }

    @Override
    public void loop() {
        follower.hold(new Pose(72, 72, 0));
        follower.update();


        Foresight foresight = (Foresight) follower.getAlgorithm();

        telemetry.addData("velocity", follower.velocity().toVector2D().x());
        telemetry.addData("targetVelocity", foresight.getTargetVelocity());
        telemetry.addData("error", Math.max(follower.velocity().toVector2D().x() - foresight.getTargetVelocity(), 0));

        telemetry.addData("Loop Time Hz", 1000/loopTime);
        telemetry.addData("Mode", follower.mode());
        telemetry.addData("Following?", follower.following());
        telemetry.addData("Busy", follower.isBusy());
        telemetry.addData("Parametric End", follower.atParametricEnd());
        telemetry.addData("TranslationalError", foresight.getTranslationalError());
        telemetry.addData("Velocity", foresight.testVelocity());
        telemetry.addData("Distance", follower.distanceToEndpoint());
        telemetry.addData("Pose", follower.pose());
        telemetry.addData("forward", forward);
        telemetry.addData("power", Arrays.toString(((Mecanum) follower.drivetrain).wheelPowers));
        telemetry.update();
    }
}
