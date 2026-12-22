package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

// Team CTRL+Z 25718
public class Shooter extends Turret{

    private static DcMotorEx shooterMotor;
    private static DcMotor feederMotor;
    private boolean shooterOn = false;
    private boolean feederOn = false;
    private double shooterPower = 0;
    private double feederPower = 0;
    private int feederDirection = 1;

    private double currentTurretAngle;

    private final VoltageSensor batt;

    public double highVelocity = 1500;
    public double lowVelocity = 1200;

    private static final double KP = 85, KF = 17;

    // Constructor
    public Shooter(HardwareMap hardwareMap, Telemetry telemetry, Follower odometry, double startAngle) {
        super(hardwareMap, telemetry, odometry, startAngle);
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

        batt = hardwareMap.get(VoltageSensor.class,"PenguinHub2");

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

    public double getShooterVelocity(){
        return this.shooterMotor.getVelocity();
    }


    public void turnShooterOn(String targetVelocity){
        if (targetVelocity.equalsIgnoreCase("High")){
            shooterMotor.setVelocity(highVelocity);
        }
        else if (targetVelocity.equalsIgnoreCase("Low")){
            shooterMotor.setVelocity(lowVelocity);
        }
    }

    public void setShooterVelocity(double targetVelocity){
        shooterMotor.setVelocity(targetVelocity);
    }

    public void turnShooterOff(){
        shooterMotor.setVelocity(0);
    }

    public double getVoltage(){
        return batt.getVoltage();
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