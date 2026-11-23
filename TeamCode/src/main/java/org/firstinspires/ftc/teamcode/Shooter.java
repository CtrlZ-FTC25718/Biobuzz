package org.firstinspires.ftc.teamcode;
import static org.firstinspires.ftc.teamcode.TurretConstants.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.sun.tools.javac.util.List;

import java.util.ArrayList;

public class Shooter {
    private final TurretAligner turret = new TurretAligner();

    private static DcMotorEx shooterMotorLeft;
    private static DcMotorEx shooterMotorRight;
    private static Servo turretServoLeft;
    private static Servo turretServoRight;
    //private static Servo hoodServo;

    //State
    private boolean shooterOn= false;
    private static final double SHOOTER_VELOCITY = 1200;

    //turret vars
    private double turretPosition = 0.5;
    private static final double TURRET_INCREMENT = 0.005;
    private static final double TURRET_MIN = 0.3;
    private static final double TURRET_MAX = 0.7;

//    private double hoodPosition = 0.5;
//    private static final double HOOD_INCREMENT = 0.005;
//    private static final double HOOD_MIN = 0.45;
//    private static final double HOOD_MAX = 0.55;


//    //shooter speed in encoder ticks per second
//    private double targetVelocity = 0;
//
//    //Controller constants
//    private double kP = 0.0001;
//    private double kF = 0.0004;
//
//    public void setTargetVelocity(double velocity){
//        targetVelocity = velocity;
//    }

    //Constructor
    public Shooter(HardwareMap map) {
        shooterMotorLeft = map.get(DcMotorEx.class, "shooterMotorLeft");
        shooterMotorLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotorLeft.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotorLeft.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        shooterMotorRight = map.get(DcMotorEx.class, "shooterMotorRight");
        shooterMotorRight.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotorRight.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotorRight.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        turretServoLeft = map.get(Servo.class, "turretServoLeft");
        turretServoRight = map.get(Servo.class,"turretServoRight");
        turretServoLeft.setPosition(turret.servoPosition(true));
        turretServoRight.setPosition(turret.servoPosition(false));

        //hoodServo = map.get(Servo.class,"hoodServo");
        //setHood(0.5);
    }

    //start shooter at target velocity
    public void startShooter(){
        shooterMotorLeft.setVelocity(SHOOTER_VELOCITY);
        shooterMotorRight.setVelocity(SHOOTER_VELOCITY);

    }

    public void stopShooter(){
        shooterMotorRight.setVelocity(0);
        shooterMotorLeft.setVelocity(0);
        shooterMotorRight.setPower(0);
        shooterMotorLeft.setPower(0);
    }

    public double getLeftVelocity(){
        return shooterMotorLeft.getVelocity();
    }

    public double getRightVelocity(){
        return shooterMotorRight.getVelocity();
    }

    public boolean getShooterState() {
        return shooterOn;
    }

    public void setShooterState(boolean newState) {
        shooterOn = newState;
    }

    public void setTurretPosition(double servoPos){
        //prevent turret from moving past limits
        //if servoPos is below min, use min
        //if servoPos is above max, use max
        turretPosition = Math.max(TURRET_MIN, Math.min(TURRET_MAX, servoPos));
        turretServoLeft.setPosition(servoPos);
        turretServoRight.setPosition(servoPos);
    }

    public void moveTurret(double joystickInput){
        if(Math.abs(joystickInput) < 0.05){
            joystickInput = 0;
        }
        double newPosition = turretPosition + joystickInput * TURRET_INCREMENT;
        setTurretPosition(newPosition);
    }
//    public void setHood(double servoPos){
//        hoodPosition = Math.max(HOOD_MIN, Math.min(HOOD_MAX, servoPos));
//        hoodServo.setPosition(servoPos);
   // }

//    public void moveHood(double input){
//        double newPosition = hoodPosition + input * HOOD_INCREMENT;
//        setHood(newPosition);
//    }

    public void updateTurret(long nowNs, long captureNs, List<TurretAligner.Tag> tags) {
        turret.measure(nowNs,12.0,0,0,0,Double.NaN);
        turret.expire(nowNs);
        if(tags != null){
            turret.frame(captureNs, nowNs, tags);
        }
        turret.expire(nowNs);
        //move both turret servos
        turretServoLeft.setPosition(turret.servoPosition(true));
        turretServoRight.setPosition(turret.servoPosition(false));
    }

    public void processTag(long captureNs, long nowNs, List<TurretAligner.Tag> tags){
        turret.frame(captureNs,nowNs,tags);
    }

    public double getTurretAngle(){
        return turret.commandDeg();
    }



    public void update() {
//        double leftVelocity = shooterMotorLeft.getVelocity();
//        double rightVelocity = shooterMotorRight.getVelocity();
//
//        //speed errors
//        double leftError = targetVelocity - leftVelocity;
//        double rightError = targetVelocity - rightVelocity;
//
//        //calc motor power
//        double leftPower = kF*targetVelocity+kP*leftError;
//        double rightPower = kF*targetVelocity+kP*rightError;
//        leftPower = Math.max(0, Math.min(1, leftPower));
//        rightPower = Math.max(0, Math.min(1, leftPower));

        if (shooterOn) {
            startShooter();

        } else {
            stopShooter();
        }


    }
    public void stop(){
        stopShooter();
    }

}
