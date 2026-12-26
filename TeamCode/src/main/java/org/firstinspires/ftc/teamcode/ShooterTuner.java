package org.firstinspires.ftc.teamcode;


import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

import java.util.Timer;

@TeleOp

public class ShooterTuner extends OpMode {

    public Intake intake;
    public DcMotorEx shooterMotor;
    private static DcMotorEx feederMotor;
    private static DcMotor intakeMotorFront;
    private static DcMotor intakeMotorBack;


    public double highVelocity = 1500;
    public double lowVelocity = 1375;

    double curTargetVelocity = highVelocity;

    double F = 19;
    double P = 85;
    double D = 40;

    double[] stepSizes = {10.0, 1.0, 0.1, 0.001, 0.0001};

    int stepIndex = 1;

    private boolean shooterOn = false;
    private boolean feederOn = false;
    private double shooterPower = 0;
    private double feederPower = 0;
    private int feederDirection = 1;
    public boolean intakeOn = false;
    public boolean shooting = false;
    public Timer waitTime;


    @Override
    public void init(){
        shooterMotor = hardwareMap.get(DcMotorEx.class,"shooterMotor");
        shooterMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooterMotor.setDirection(DcMotorEx.Direction.REVERSE);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, D, F);
        shooterMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER,pidfCoefficients);
        telemetry.addLine("Init complete");

        feederMotor = hardwareMap.get(DcMotorEx.class, "feederMotor");
        feederMotor.setDirection(DcMotorEx.Direction.REVERSE);
        feederMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);



        intakeMotorFront = hardwareMap.get(DcMotor.class, "intakeMotorFront");
        intakeMotorFront.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotorFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotorFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intakeMotorBack = hardwareMap.get(DcMotor.class, "intakeMotorBack");
        intakeMotorBack.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotorBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotorBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake = new Intake(hardwareMap);
    }



    @Override
    public void loop(){
        // get all our gamepad commands
        // set target velocity
        //update telemetry

        if(gamepad1.leftTriggerWasPressed()){
            highVelocity -=25;
        }

        if(gamepad1.rightTriggerWasPressed()){
            highVelocity +=25;
        }

        if(gamepad1.aWasPressed()){
            setFeederPower(1.0);
            //setShooterPower(1.0);
            shooterMotor.setVelocity(curTargetVelocity);
            shooting = true;
            updateShooter();
        }

        if(gamepad1.xWasPressed()){
            setFeederPower(0);
            setShooterPower(0);
            shooting = false;
            updateShooter();
        }

        if (gamepad1.yWasPressed()) {
            if(curTargetVelocity == highVelocity){
                curTargetVelocity = lowVelocity;

            }else {curTargetVelocity = highVelocity; }
        }

        if(gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        if(gamepad1.dpadLeftWasPressed()){
            F -= stepSizes[stepIndex];
        }

        if(gamepad1.dpadRightWasPressed()){
            F +=stepSizes[stepIndex];
        }

        if(gamepad1.dpadUpWasPressed()){
            P += stepSizes[stepIndex];
        }

        if(gamepad1.dpadDownWasPressed()){
            P -= stepSizes[stepIndex];
        }

        if(gamepad1.right_stick_button){
            D += stepSizes[stepIndex];
        }

        if(gamepad1.left_stick_button){
            D -= stepSizes[stepIndex];
        }

        if(gamepad1.rightBumperWasPressed()){
            intakeMotorFront.setPower(1.0);
            intakeMotorBack.setPower(1.0);
            setFeederPower(0.3);
            updateShooter();

            intakeOn = true;
        }

        if(gamepad1.leftBumperWasPressed()){
            intakeMotorFront.setPower(0);
            intakeMotorBack.setPower(0);
            setFeederPower(0);
            updateShooter();

            intakeOn = false;
        }

        if (intakeOn && intake.isBall1InSlot()) {
            setFeederPower(0);
        }
        else if (shooting) {
            setFeederPower(1);
        }


        // set new PIDF coefficients
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, D, F);
        shooterMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER,pidfCoefficients);

        //set velocity
        shooterMotor.setVelocity(curTargetVelocity);

        double curVelocity = shooterMotor.getVelocity();
        double error = curTargetVelocity - curVelocity;

        updateShooter();

        telemetry.addData("Target Velocity", curTargetVelocity);
        telemetry.addData("Current Velocity", "%.2f",curVelocity);
        telemetry.addData("Error","%.2f",error);
        telemetry.addLine("-------------------------");
        telemetry.addData("Tuning P", "%.4f (D-Pad U/D)",P);
        telemetry.addData("Tuning D","%.4f (JoyStick Btn L/R)",D);
        telemetry.addData("Tuning F","%.4f (D-Pad L/R)", F);
        telemetry.addData("Step Size","%.4f (B Button)",stepSizes[stepIndex]);
    }
    public void setFeederPower(double newPower){
        feederPower = Range.clip(newPower, -1,1);
    }
    public void updateShooter() {
        //Set Power

        // Set feeder Power and Direction
        feederMotor.setPower(feederPower * feederDirection);
        shooterMotor.setPower(shooterPower);

        // Set states
        setFeederState();
        setShooterState();
    }
    public void setFeederState(){
        feederOn = feederPower != 0;
    }
    public void setShooterState(){
        shooterOn = shooterPower > 0;
    }
    public void setShooterPower(double newPower){
        shooterPower = Range.clip(newPower,0,1);

    }


}
