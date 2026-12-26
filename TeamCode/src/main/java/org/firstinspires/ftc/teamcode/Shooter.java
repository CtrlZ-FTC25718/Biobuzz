package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.shaping.ShapingConfig;
import org.firstinspires.ftc.teamcode.shaping.ShooterRun;
import org.firstinspires.ftc.teamcode.shaping.ShapingFiles;

import java.io.IOException;
import java.util.ArrayList;

// Team CTRL+Z 25718
public class Shooter extends Turret{

    private static DcMotorEx shooterMotor;
    private static DcMotor feederMotor;
    private boolean shooterOn = false;
    private boolean feederOn = false;
    private double shooterPower = 0;
    private double feederPower = 0;
    private int feederDirection = 1;
    private double fireStart = 0;
    private int fireType = 4;
    private double fireBias = 0.0;
    private double fireDuration = 0.0;
    private double finalWait = 0.0;
    private double steadyVelocity;
    private double steadySince;
    private boolean isSpinning = false;
    private boolean isWaiting = false;
    private double nominalShootVel = 1400;
    private boolean isAuto = false;
    private double autoTimeout = 2.0;
    private double[] velocityBuffer = new double[5];

    private ArrayList<ShooterRun> reference;

    private double currentTurretAngle;

    private final VoltageSensor batt;

    public double highVelocity = 1400;
    public double lowVelocity = 1000;

    public static final double KP = 86, KF = 18;

    // Constructor
    public Shooter(HardwareMap hardwareMap, Telemetry telemetry, Follower odometry, double startAngle, double nominalShootVel, boolean isAuto) throws IOException {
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

        // Load Shooter Config
        this.reference = new ArrayList<ShooterRun>();
        try {
            for (int i = 0; i < 4; i++) {
                this.reference.add(ShooterRun.load(ShapingFiles.reference(i + 1)));
            }
        } catch (IOException e) {
            throw new IOException("Could not load shaped reference. Run Shooter 3: Shaped first.");
        }

        this.nominalShootVel = nominalShootVel;
        this.isAuto = isAuto;

        this.velocityBuffer = new double[]{0, 0, 0, 0, 0};

    }

    private void updateVelocity() {
        for (int i = 0; i < velocityBuffer.length - 1; i++) {
            velocityBuffer[i] = velocityBuffer[i + 1];
        }
        velocityBuffer[velocityBuffer.length - 1] = shooterMotor.getVelocity();
    }

    public double getShooterVelocity() {
        double sum = 0;
        for (int i = 0; i < velocityBuffer.length; i++) {
            sum += velocityBuffer[i];
        }
        return sum / velocityBuffer.length;
    }

    public void setAutoTimeout(double timeout) {
        this.autoTimeout = timeout;
    }

    private boolean isAuto() {
        return this.isAuto;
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
        // Sample once per loop so the average covers 5 loops
        this.updateVelocity();

        // Set feeder Power and Direction
        feederMotor.setPower(feederPower * feederDirection);
        if(this.checkFireReadiness()) {
            this.fireStart = this.timer.seconds();
            this.setFeederPower(1.0);
        }
        if(this.isFiring()) {
            this.updateFire();
        } else {
            this.setShooterVelocity(0);
        }

        // Set states
        setShooterState();
        setFeederState();
    }

    public void startFire(int type, double bias, double duration) {
        this.fireType = type;
        this.fireBias = bias;
        this.fireDuration = duration;
        this.spinUp(bias);
    }

    public void updateFire() {
        if(this.fireType >=1 && this.fireType <=4) {
            ShooterRun profile = this.reference.get(this.fireType - 1);
            double ref = profile.referenceAt(this.timer.seconds() - this.fireStart + ShapingConfig.PRE_FEED_SECONDS);
            this.setShooterVelocity(ref + this.fireBias);
        }
    }

    public boolean hasRecentlyFired() {
        if(Math.abs(this.fireDuration - this.timer.seconds() + this.fireStart) < 0.25){
            this.setFeederPower(0.2);
            return true;
        }
        return false;
    }

    public boolean isFiring() {
        this.hasRecentlyFired();
        return (this.fireDuration > this.timer.seconds() - this.fireStart);
    }

    private void spinUp(double bias) {
        this.setShooterVelocity(nominalShootVel + bias);
        this.steadyVelocity = 0;
        this.steadySince = 0;
        timer.reset();
        this.isSpinning = true;
    }

    private boolean checkFireReadiness() {
        if (Math.abs(this.getShooterVelocity() - steadyVelocity) > 80) {
            steadyVelocity = this.getShooterVelocity();
            steadySince = this.timer.seconds();
        }
        if (this.isSpinning && this.timer.seconds() - steadySince > 0.3 && Math.abs(this.getShooterVelocity() - nominalShootVel) < ShapingConfig.READY_TOLERANCE) {
            this.isSpinning = false;
            return true;
        }
        if (this.isAuto() && this.isSpinning && this.timer.seconds() - this.fireStart > this.autoTimeout) {
            this.isSpinning = false;
            return true;
        }
        return false;
    }
}