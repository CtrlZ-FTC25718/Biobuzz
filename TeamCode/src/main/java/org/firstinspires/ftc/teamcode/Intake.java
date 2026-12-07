package org.firstinspires.ftc.teamcode;

//Imports
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;

//Hardware

public class Intake {

    private static DcMotor intakeMotorFront;
    private static DcMotor intakeMotorBack;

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

    public void updateIntake() {
        if (intakeFrontOn) {
            intakeMotorFront.setPower(intakeFrontDirection);

        } else {
            intakeMotorFront.setPower(0.0);
        }

        if (intakeBackOn) {
            intakeMotorBack.setPower(intakeFrontDirection);

        } else {
            intakeMotorBack.setPower(0.0);
        }
    }
}
