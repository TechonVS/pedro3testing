package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Vector;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Alliance;

@Configurable
public class ServoTurret{

    Servo turret1;
    Servo turret2;




    public static int lowerLimit = 0;
    public static int upperLimit = 1;
    public static double ServoOffset1 = 0;
    public static double ServoOffset2 = 0;



    double goalX, goalY;
    Pose realGoalPose;




    double robotToGoalAngle;
    double turretToGoalAngle;

    public double distanceToGoal = 0;

    public double heading;

    public double offsetY;
    public double offsetX;

    double driveGearTeeth = 32.0;
    double bigGearTeeth = 110.0;
    double gearRatio = bigGearTeeth/driveGearTeeth;

    Alliance alliance;
    boolean isTracking = false;

    public void setGoalPos(double x, double y) {
        goalX = x;
        goalY = y;
    }
    Pose robotPos;

    public ServoTurret(HardwareMap hardwareMap, Alliance alliance) {
//        turret = new MotorEx(hardwareMap, "turret", Motor.GoBILDA.RPM_223);
//        turret.setRunMode(Motor.RunMode.PositionControl);
//        turret.setInverted(false);
//        turret.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
//        turret.resetEncoder();
//        turret.setTargetPosition(0);
//        turret.set(1);
        turret1 = hardwareMap.get(Servo.class, "turret1");
        turret2 = hardwareMap.get(Servo.class, "turret2");
        turret1.setDirection(Servo.Direction.FORWARD);



        this.alliance = alliance;
        if (alliance == Alliance.RED) {
            setGoalPos(144, 144);
            realGoalPose = new Pose(144, 139);
        } else if (alliance == Alliance.BLUE) {
            setGoalPos(0, 144);
            realGoalPose = new Pose(0, 139);
        } else {
            setGoalPos(130, 134);
        }

    }


    public void run(Pose pose) {
        robotPos = pose;


        heading = robotPos.heading();
        double dx = goalX - robotPos.x();
        double dy = goalY - robotPos.y();

        robotToGoalAngle = Math.toDegrees(Math.atan2(dy, dx));
        distanceToGoal = Math.hypot(dy, dx);


        turretToGoalAngle = robotToGoalAngle - Math.toDegrees(robotPos.heading());
        turretToGoalAngle = AngleUnit.normalizeDegrees(turretToGoalAngle);


        if (isTracking) {
            TurretSetPos(turretToGoalAngle);
        }
//        } else {
//            TurretSetPos(0);
//        }
    }

    public void TurretSetPos(double PosDeg) {
        if (PosDeg > 135) {
            PosDeg = 135;
        } else if (PosDeg < -135) {
            PosDeg = -135;
        }
        double countPerDegree = (double) 1/270;
        double turretTargetPos = (countPerDegree * PosDeg) + 0.5;
        //int turretTargetPos = (int) Math.round((PosDeg / 360) * turret.getCPR() * gearRatio);


//        if (turretTargetPos > (int) (185 * (countPerDegree * gearRatio))){
//            turretTargetPos -= (int) (360 * (countPerDegree * gearRatio));
//        } else if (turretTargetPos > (int) (-185 * (countPerDegree * gearRatio))){
//            turretTargetPos += (int) (360 * (countPerDegree * gearRatio));
//        }


        if (turretTargetPos > upperLimit) {
            turretTargetPos = upperLimit;
        } else if (turretTargetPos < lowerLimit) {
            turretTargetPos = lowerLimit;
        }
        turret1.setPosition(turretTargetPos + ServoOffset1);
        turret2.setPosition(turretTargetPos + ServoOffset2);
    }

    public void TurretRAWSetPos(double pos){
        turret1.setPosition(pos);
        turret2.setPosition(pos);
    }
    public Pose moveGoalSOTMThing(double t, Vector velo, Vector accel) {
        //vt - 0.5at^2
        Vector veloComp = velo.times(t); //vt
        Vector accelComp = accel.times(t*t).times(0.5); //0.5at^2
        return new Pose(
                realGoalPose.x()- (veloComp.toVector2D().x()-accelComp.toVector2D().x()),
                realGoalPose.x()- (veloComp.toVector2D().y()-accelComp.toVector2D().y())
        );
    }

    public double getTurretToGoalAngle() {
        return turretToGoalAngle;
    }

    public double getDistanceToGoal(){
        return distanceToGoal;
    }
    public void startTracking(){
        isTracking = true;
    }
    public void stopTracking(){

        isTracking = false;
    }

    public boolean isTracking(){
        return isTracking;
    }
    public Command start(){
        return instant(this::startTracking);
    }
    public Command stop(){
        return instant(this::stopTracking);
    }
    public Command pos(double pos){
        return instant(() -> TurretSetPos(pos));
    }
    public double getPos() { return turret1.getPosition(); }

}
