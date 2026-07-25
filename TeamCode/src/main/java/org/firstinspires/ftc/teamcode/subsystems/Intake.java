package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.*;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorImpl;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class Intake {
    DcMotorEx intake;
    DcMotorEx transfer;
    Servo stopper;
    Telemetry telemetry;
    private Mode mode = Mode.OFF;
    public static double fastPower = -1;
    public static double slowPower = -0.3;
    public static double offPower = 0;
    public static double reversePower = 1;
    public static double shortReverseTimeMs = 400;
    public boolean stopperOpen = false;


    public Intake(HardwareMap hardwareMap, Telemetry telemetry){
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class,"transfer");
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        stopper = hardwareMap.get(Servo.class, "stopper");
        this.telemetry = telemetry;
    }

    public void run(){
        intake.setPower(1);
        transfer.setPower(1);
    }

    public void eject(){
        intake.setPower(-0.5);
        transfer.setPower(-0.5);
    }

    public void kill(){
        intake.setPower(0);
        transfer.setPower(0);
    }


    public void Hold(){
        intake.setPower(0.3);
    }
    public void openStopper(){
        stopper.setPosition(0);
        stopperOpen = true;
    }
    public void closeStopper(){
        stopper.setPosition(0.3);
        stopperOpen = false;
    }
    public void setStopperPos(double pos){
        stopper.setPosition(pos);
    }
    public double getStopperPos(){
        return stopper.getPosition();
    }

    public Command on() {
        return instant(() -> mode = Mode.ON).requiring(intake);
    }

    public Command off() {
        return instant(() -> mode = Mode.OFF).requiring(intake);
    }
    public Command transfer(){return instant(() -> mode = Mode.SHOOTING).requiring(intake);}

    public Command reverse() {
        return instant(() -> mode = Mode.REVERSE).requiring(intake);
    }

    public Command shortReverse() {
        return reverse().then(waitMs(shortReverseTimeMs)).then(on());
    }

    public Command stopperOpen() {
        return instant(this::openStopper);
    }

    public Command stopperClose() {
        return instant(this::closeStopper);
    }

    public Command toggle() {
        return conditional(() -> mode == Mode.OFF, on(), off());
    }
    public void periodic() {
        boolean slowMode = false;

        switch (mode) {
                case ON:
                    intake.setPower(fastPower);
                    transfer.setPower(slowPower);
                    break;
                case OFF:
                    intake.setPower(offPower);
                    transfer.setPower(offPower);
                    break;
                case SHOOTING:
                    intake.setPower(fastPower);
                    transfer.setPower(fastPower);
                    break;
                case REVERSE:
                    intake.setPower(reversePower);
                    transfer.setPower(reversePower);
                    break;

            }

            telemetry.addData("Intake Current", intake.getCurrent(CurrentUnit.MILLIAMPS));
            telemetry.addData("Intake Velocity", intake.getVelocity());
        }
    }

    enum Mode {
        ON,
        OFF,
        SHOOTING,
        REVERSE
    }

