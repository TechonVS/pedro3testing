package org.firstinspires.ftc.teamcode.opModes.auto; // make sure this aligns with class location

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.OpModeStorage.kp;
import static org.firstinspires.ftc.teamcode.OpModeStorage.ks;
import static org.firstinspires.ftc.teamcode.OpModeStorage.kv;
import static org.firstinspires.ftc.teamcode.OpModeStorage.pose;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.math.Pose;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.ServoTurret;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@Autonomous(name = "Red far leave the line", group = "Leave line")
public class LeaveStartLineRed extends LinearOpMode {

    private Follower follower;
    Alliance alliance = Alliance.RED;
    Pose startPose, endPose;
    Intake intake;
    Shooter shooter;
    ServoTurret turret;

    public void buildPaths(){
        PoseFactory p = PoseFactory.degrees();
        
        startPose = p.of(88, 7, 90);
        endPose = p.of(88, 24, 90);
    }

    public Command autoRoutine() {
        return sequential(
                //preload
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
