package org.firstinspires.ftc.teamcode;

//Imports
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;

//Hardware

public class Intake {

    private static DcMotor intakeMotorFront;
    private static DcMotor intakeMotorBack;
    private static DigitalChannel breakBeam1;
    private static DigitalChannel breakBeam2;
    private static DigitalChannel breakBeam3;
    private static DigitalChannel breakBeam4;

    private int ballCount = 0;
    private static final int MAX_BALLS = 4;
    private boolean intakeFull = false;

    //State
//    private double power;
    private boolean intakeFrontOn;
    private boolean intakeBackOn;

    private int intakeFrontDirection;
    private int intakeBackDirection;

    //Constructor
    public Intake(HardwareMap map) {
        intakeMotorFront = map.get(DcMotor.class, "intakeMotorFront");
        intakeMotorFront.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotorFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotorFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intakeMotorBack = map.get(DcMotor.class, "intakeMotorBack");
        intakeMotorBack.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotorBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotorBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intakeFrontDirection = 1;
        intakeBackDirection = 1; //Default direction is forward (intake mode)

        breakBeam1 = map.get(DigitalChannel.class,"breakBeam1");
        breakBeam2 = map.get(DigitalChannel.class,"breakBeam2");
        breakBeam3 = map.get(DigitalChannel.class,"breakBeam3");
        breakBeam4 = map.get(DigitalChannel.class,"breakBeam4");

        breakBeam1.setMode(DigitalChannel.Mode.INPUT);
        breakBeam2.setMode(DigitalChannel.Mode.INPUT);
        breakBeam3.setMode(DigitalChannel.Mode.INPUT);
        breakBeam4.setMode(DigitalChannel.Mode.INPUT);

    }

    public int getIntakeFrontDirection() {
        return intakeFrontDirection;
    }

    public int getIntakeBackDirection() {
        return intakeBackDirection;
    }

    public void setIntakeFrontDirection(int newDirection) { //Direction can be +1 or -1 to set direction
        intakeFrontDirection = newDirection;
    }

    public void setIntakeBackDirection(int newDirection) { //Direction can be +1 or -1 to set direction
        intakeBackDirection = newDirection;
    }

    public boolean getIntakeFrontState() {
        return intakeFrontOn;
    }

    public boolean getIntakeBackState() {
        return intakeBackOn;
    }

    public void setIntakeFrontState(boolean newState) {
        intakeFrontOn = newState;
    }

    public void setIntakeBackState(boolean newState) {
        intakeBackOn = newState;
    }

    public void setIntakeOn(boolean newState){
        setIntakeFrontState(newState);
        setIntakeBackState(newState);
    }

    public int getBallCount(){
        return ballCount;
    }

    public void testSensors(Telemetry telemetry){
        telemetry.addData("Beam 1", breakBeam1.getState());
        telemetry.addData("Beam 2", breakBeam2.getState());
        telemetry.addData("Beam 3", breakBeam3.getState());
        telemetry.addData("Beam 4", breakBeam4.getState());
    }

    public boolean isIntakeFull(){
        return intakeFull;
    }

    public void updateBallCount(){
        ballCount = 0;

        if(!breakBeam1.getState()){
            ballCount++;
        }
        if(!breakBeam2.getState()){
            ballCount++;
        }
        if(!breakBeam3.getState()){
            ballCount++;
        }
        if(!breakBeam4.getState()){
            ballCount++;
        }
        intakeFull = (ballCount >= MAX_BALLS);
    }

    public boolean isBall1InSlot(){ return !breakBeam1.getState();}
    public boolean isBall2InSlot(){ return !breakBeam2.getState();}
    public boolean isBall3InSlot(){ return !breakBeam3.getState();}
    public boolean isBall4InSlot(){ return !breakBeam4.getState();}

    public void updateIntake() {
        updateBallCount();

        if (intakeFrontOn && !intakeFull) {
            intakeMotorFront.setPower(intakeFrontDirection);

        } else {
            intakeMotorFront.setPower(0.0);
        }

        if (intakeBackOn) {
            intakeMotorBack.setPower(intakeBackDirection);

        } else {
            intakeMotorBack.setPower(0.0);
        }
    }
}
