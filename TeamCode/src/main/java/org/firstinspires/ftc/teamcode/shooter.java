package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;
import java.lang.Math;

// Team CTRL+Z 25718
public class shooter {

    private static DcMotorEx shooterMotor;
    private static DcMotor feederMotor;
    private boolean shooterOn = false;
    private boolean feederOn = false;
    private double shooterPower = 0;
    private double feederPower = 0;
    private int feederDirection = 1;

    public double highVelocity = 2000;
    public double lowVelocity = 1200;

    private static final double KP = 75, KF = 17;

    // Constructor
    public shooter(HardwareMap hardwareMap) {
        // Define shooterMotor
        shooterMotor = hardwareMap.get(DcMotorEx.class,"shooterMotor");
        shooterMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooterMotor.setDirection(DcMotorEx.Direction.REVERSE);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(KP, 0, 0, KF);
        shooterMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER,pidfCoefficients);

        // Define feederMotor
        feederMotor = hardwareMap.get(DcMotorEx.class, "feederMotor");
        feederMotor.setDirection(DcMotorEx.Direction.REVERSE);
        feederMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        // Shooter and Feeder Motor state
        shooterOn = false;
        feederOn = false;
    }

    public void setShooterState(){
        shooterOn = shooterPower > 0;
    }

    public void setFeederState(){
        feederOn = feederPower != 0;
    }

    public void setFeederPower(double newPower){
        feederPower = Range.clip(newPower, -1,1);
    }

    public void setFeederDirection(int newDirection){
        // +1 = Feed to shooterMotor; -1 Keep in tunnel
        feederDirection = newDirection;
    }

    public void turnShooterOn(String targetVelocity){
        if (targetVelocity.equalsIgnoreCase("High")){
            shooterMotor.setVelocity(highVelocity);
        }
        else if (targetVelocity.equalsIgnoreCase("Low")){
            shooterMotor.setVelocity(lowVelocity);
        }
    }

    public void turnShooterOff(){
        shooterMotor.setVelocity(0);
    }

    // Update Shooter State
    public void updateShooter() {
        // Set feeder Power and Direction
        feederMotor.setPower(feederPower * feederDirection);

        // Set states
        setShooterState();
        setFeederState();
    }
}