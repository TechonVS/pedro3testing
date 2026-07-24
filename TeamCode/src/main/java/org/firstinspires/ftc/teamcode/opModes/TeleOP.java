package org.firstinspires.ftc.teamcode.opModes;


import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.util.TelemetryData;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Drawing;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.LimeLight;
import org.firstinspires.ftc.teamcode.subsystems.ServoTurret;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;

import static org.firstinspires.ftc.teamcode.OpModeStorage.kp;
import static org.firstinspires.ftc.teamcode.OpModeStorage.ks;
import static org.firstinspires.ftc.teamcode.OpModeStorage.kt;
import static org.firstinspires.ftc.teamcode.OpModeStorage.kv;
import static org.firstinspires.ftc.teamcode.OpModeStorage.pose;

@Configurable
@TeleOp (name = "TeleOP")
public class TeleOP extends LinearOpMode {
    Follower follower;
    TelemetryData telemetryData = new TelemetryData(telemetry);
    LimeLight limelight;
    Shooter shooter;
    Intake intake;
    FieldManager fieldView = PanelsField.INSTANCE.getField();
    ServoTurret turret;
    public static boolean autoDrive;
    public static double closeZoneVelo = 1150;
    public static double farZoneVelo = 1500;
    public static double TuningShooterVelocity = 1740;
    public static double TuningShooterHoodPos = 0.85;
    double driveDivisor = 1;
    Pose3D limelightPose;
    boolean sotm = true;
    TelemetryManager telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();




    @Override
    public void runOpMode() {
        ElapsedTime loopTimer = new ElapsedTime();
        ElapsedTime telemetryTimer = new ElapsedTime();
        follower = Constants.create(hardwareMap);
        limelight = new LimeLight(hardwareMap, OpModeStorage.alliance);
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap, telemetry);
        turret = new ServoTurret(hardwareMap, OpModeStorage.alliance);
        follower.setPose(pose);
        follower.update();
        follower.manual(new DrivePowers(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x));

        limelight.setPose(follower.pose());
        fieldView.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
        waitForStart();
        telemetryTimer.reset();

        //##########################################################
        //everything above runs when init
        //#########################################################
        turret.startTracking();
        while (opModeIsActive()) {
            Scheduler.execute();
            limelight.run();
            turret.run(follower.pose());
            shooter.run();
            intake.periodic();
//            if (sotm) {
//                Pose sotmGoalPose = turret.moveGoalSOTMThing(kt, follower.velocity(), follower.a);
//                turret.setGoalPos(sotmGoalPose.x(), sotmGoalPose.y());
//            }

            shooter.setPIDFCoeffs(kp, 0, 0, 0);
            shooter.setFeedforward(ks, kv, 0);
            limelight.setPose(follower.pose());
            if (limelight.canRelocalize()) {
                follower.setPose(new Pose(limelight.getPoseFromLimelight().x(), limelight.getPoseFromLimelight().y(), limelight.getPoseFromLimelight().heading()));
            }
            follower.manual(new DrivePowers(-gamepad1.left_stick_y / driveDivisor, -gamepad1.left_stick_x / driveDivisor, -gamepad1.right_stick_x / driveDivisor));


            if (gamepad1.leftBumperWasPressed()){schedule(intake.transfer());}
            if (gamepad1.rightBumperWasPressed()){schedule(intake.transfer());}
            if (gamepad1.leftBumperWasReleased()) {schedule(intake.off());}
            if (gamepad1.rightBumperWasReleased()) {schedule(intake.off());}

            if (gamepad2.leftBumperWasPressed()){schedule(intake.on());}
            if (gamepad2.rightBumperWasPressed()){schedule(intake.transfer());}

            if (gamepad2.leftBumperWasReleased()) {schedule(intake.off());}
            if (gamepad2.rightBumperWasReleased()) {schedule(intake.off());}

            if (gamepad1.dpadRightWasPressed()) {schedule(intake.stopperOpen());}
            if (gamepad1.dpadLeftWasPressed()) {schedule(intake.stopperClose());}

            if (gamepad2.dpadLeftWasPressed()) {schedule(intake.stopperOpen());}
            if (gamepad2.dpadRightWasPressed()) {schedule(intake.stopperClose());}

            if (gamepad1.dpadUpWasPressed()) {schedule(shooter.interpLUTVelo(turret.getDistanceToGoal()));}
            if (gamepad1.dpadDownWasPressed()) {schedule(shooter.off());}

            if (gamepad2.dpadDownWasPressed()) {schedule(shooter.off());}
            if (gamepad2.dpadUpWasPressed()) {schedule(shooter.interpLUTVelo(turret.getDistanceToGoal()));}
            if (gamepad2.squareWasPressed()) {turret.startTracking();}
            if (gamepad1.optionsWasPressed()) {
                schedule(shooter.setVelo(TuningShooterVelocity));
                schedule(shooter.setHoodPos(TuningShooterHoodPos));
            }
            if (gamepad1.shareWasPressed()) {
                schedule(instant(() -> shooter.kill()));
            }
            if (gamepad2.crossWasPressed()) {schedule(sequential(shooter.setHoodPos(1), waitMs(3000), shooter.setHoodPos(0)));}
            if (gamepad2.triangleWasPressed()) {schedule(intake.reverse());}
            if (gamepad2.triangleWasReleased()) {schedule(intake.off());}

            if (intake.stopperOpen){
                gamepad2.setLedColor(255, 0, 255, 200);
            }


            follower.update();
            //turret.startTracking();

            //this line will activate turret tracking permanently (ish)
            telemetryData.addData("--------------------------", "");
            telemetryData.addData("OPMODE TELEMETRY", "");
            telemetryData.addData("Alliance", (OpModeStorage.alliance == Alliance.RED) ? "RED" : "BLUE");
            telemetryData.addData("Loop Time", loopTimer.milliseconds());
            telemetryData.addData("--------------------------", "");
            telemetryData.addData("STOPPER OPEN??????????", intake.stopperOpen);
            telemetryData.addData("--------------------------", "");
            telemetryData.addData("DRIVETRAIN TELEMETRY", "");
            telemetryData.addData("X", follower.pose().x());
            telemetryData.addData("Y", follower.pose().y());
            telemetryData.addData("Heading", Math.toDegrees(follower.pose().heading()));
            telemetryData.addData("--------------------------", "");
            telemetryData.addData("SHOOTER TELEMETRY", "");
            telemetryData.addData("Shooter CURRENT speed", shooter.getCurrentVelo());
            telemetryData.addData("Shooter TARGET speed", shooter.getTargetVelo());
            telemetryData.addData("Shooter POWER", shooter.getShooterPower());
            telemetryData.addData("kP", kp);
            telemetryData.addData("kV", kv);
            telemetryData.addData("kS", ks);
            telemetryData.addData("--------------------------", "");
            telemetryData.addData("TURRET TELEMETRY", "");
            telemetryData.addData("turret pos in ticks", turret.getPos());
            telemetryData.addData("turret angle", turret.getTurretToGoalAngle());
            telemetryData.addData("turret distance", turret.getDistanceToGoal());
            telemetryData.addData("--------------------------", "");
            telemetryData.addData("LIMELIGHT TELEMETRY", "");
            telemetryData.addData("canRelocalise", limelight.canRelocalize());
            if (limelight.canRelocalize()) {
                telemetryData.addData("limelight x", limelight.getPoseFromLimelight().x());
                telemetryData.addData("limelight y", limelight.getPoseFromLimelight().y());
                telemetryData.addData("limelight heading", Math.toDegrees(limelight.getPoseFromLimelight().heading()));
            }
            telemetryM.addData("--------------------------", "");
            telemetryM.addData("Shooter CURRENT speed", shooter.getCurrentVelo());
            telemetryM.addData("Shooter TARGET speed", shooter.getTargetVelo());
            telemetryM.addData("Shooter POWER", shooter.getShooterPower());
            telemetryM.addData("kP", kp);
            telemetryM.addData("kV", kv);
            telemetryM.addData("kS", ks);
            telemetryM.update();
            Drawing.drawRobot(follower.pose());
            if (limelight.canRelocalize()) {Drawing.drawRobot(limelight.getPoseFromLimelight());}
            fieldView.update();
            telemetryData.update();
            telemetryTimer.reset();
            loopTimer.reset();
        }
    }


}