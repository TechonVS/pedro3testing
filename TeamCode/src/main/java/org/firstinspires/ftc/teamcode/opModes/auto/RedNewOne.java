package org.firstinspires.ftc.teamcode.opModes.auto;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import static org.firstinspires.ftc.teamcode.OpModeStorage.kp;
import static org.firstinspires.ftc.teamcode.OpModeStorage.ks;
import static org.firstinspires.ftc.teamcode.OpModeStorage.kv;
import static org.firstinspires.ftc.teamcode.OpModeStorage.pose;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.ServoTurret;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@Autonomous (name = "Red working auto")
public class RedNewOne extends LinearOpMode {
    //esther wanted to call this steves lava chicken
    private Follower follower;
    Alliance alliance = Alliance.RED;

    Intake intake;
    Shooter shooter;
    ServoTurret turret;

//    Pose startPose = new Pose(88, 7.5, Math.toRadians(90));
//    Pose pickUpOneAlign = new Pose(88, 42, Math.toRadians(0));
//    Pose pickUpOne = new Pose(131, 42);
//    Pose shootPose = new Pose(88, 9, Math.toRadians(90));
//    Pose endPos = new Pose(120, 9);
    Pose startPose, pickUpOneAlign, pickUpOne, shootPose, endPose;


    public void buildPaths() {
        PoseFactory p = PoseFactory.degrees();
        startPose = p.of(88, 7.5, 90);
        pickUpOneAlign = p.of(88, 42, 0);
        pickUpOne = p.of(131, 42, 0);
        shootPose = p.of(88, 9, 90);
        endPose = p.of(120, 9, 90);
    }

    public Command autoRoutine() {
        return sequential(
                turret.start(),
                shooter.setHoodPos(0.75),
                shooter.setVelo(1680),
                //shoot preload
                waitMs(1500),
                intake.stopperOpen(),
                intake.transfer(),
                waitMs(3000),
                shooter.off(),
                waitMs(5000),
                //pickup close
//                instant(()-> follower.follow(line(startPose, pickUpOneAlign).linear(startPose, pickUpOneAlign))),
//                intake.stopperClose(),
//                intake.transfer(),
//                instant(()-> follower.follow(line(pickUpOneAlign, pickUpOne).constant(pickUpOne))),
//                waitMs(1500),
//                instant(()-> follower.follow(line(pickUpOne, startPose))),
//                //shoot pickup close
//                waitMs(2500),
//                intake.stopperOpen(),
//                intake.transfer(),
//                waitMs(2000),
                //leave
                instant(()-> follower.follow(line(startPose, endPose).constant(startPose)))
        );
    }

    @Override
    public void runOpMode() throws InterruptedException {
        shooter = new Shooter(hardwareMap);
        turret = new ServoTurret(hardwareMap, alliance);
        intake = new Intake(hardwareMap, telemetry);
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        buildPaths();
        follower.setPose(startPose);
follower.update();
        waitForStart();
        schedule(autoRoutine());
        OpModeStorage.alliance = this.alliance;
        shooter.setPIDFCoeffs(kp, 0, 0, 0);
        shooter.setFeedforward(ks, kv, 0);
        while (opModeIsActive()) {
            follower.update();
            turret.run(follower.pose());
            shooter.run();
            intake.periodic();

            Scheduler.execute();
            // Feedback to Driver Hub for debugging
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }
            telemetry.update();
            pose = follower.pose();
        }
    }
}