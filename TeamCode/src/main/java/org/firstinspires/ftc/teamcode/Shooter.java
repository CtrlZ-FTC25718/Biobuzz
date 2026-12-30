package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ThreadPool;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;
import java.util.concurrent.TimeUnit;


// Team CTRL+Z 25718
public class Shooter extends Turret{

    private static DcMotorEx shooterMotor;
    private static DcMotor feederMotor;
    // Separate from the turret's timer, because every shot resets this one
    private final ElapsedTime shotTimer = new ElapsedTime();
    private boolean shooterOn = false;
    private boolean feederOn = false;
    private double shooterPower = 0;
    private double feederPower = 0;
    private int feederDirection = 1;
    private double fireStart = 0;
    private double fireBias = 0.0;
    private double fireDuration = 0.0;
    private double finalWait = 0.0;
    private double steadyVelocity;
    private double steadySince;
    private boolean isSpinning = false;
    private boolean isWaiting = false;
    private boolean quickStart = false; // See startQuickFire()
    private boolean ballsSettled = true;
    private double nextPulse = 0; // When the next feeder pulse may start, on the shot timer
    private volatile boolean pulsing = false; // While true, only endPulse() may change the feeder motor
    private boolean preFiring = false;
    private boolean feedAllowed = true; // While false, no new feeder pulse starts
    private double boost = 0; // Added to every velocity, also during a shot
    private double preFireVelocity = 0;
    private double nominalShootVel = 1400;
    private boolean isAuto = false;
    private double autoTimeout = 2.0;
    private double[] velocityBuffer = new double[5]; // Size is only set here

    private double currentTurretAngle;

    private final BatteryBuffer batt;
    private double gainScale = 1; // Battery correction in the current motor gains
    private double targetVelocity = 0; // Last one sent to the motor

    public double highVelocity = 1400;
    public double lowVelocity = 1000;

    public static final double KP = 86, KF = 17; // The target velocity was tuned with these

    // Ready check. Relies on the averaged velocity.
    private static final double STEADY_BAND = 20;
    private static final double STEADY_SECONDS = 0.25;

    // Constructor
    public Shooter(HardwareMap hardwareMap, Telemetry telemetry, Follower odometry, double startAngle, double nominalShootVel, boolean isAuto) {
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
        feederMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE); // Ends feeder pulses sharply
        feederMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        batt = new BatteryBuffer(hardwareMap);
        this.updateGains();

        // Shooter and Feeder Motor state
        shooterOn = false;
        feederOn = false;

        this.nominalShootVel = nominalShootVel;
        this.isAuto = isAuto;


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

    /** Matches the motor gains to the battery. The same velocity error then gives the same motor voltage as in tuning. */
    private void updateGains() {
        double scale = batt.getScale(1.15);
        if (Math.abs(scale - this.gainScale) < 0.01) return; // Each change is a slow write to the hub
        this.gainScale = scale;
        shooterMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(KP * scale, 0, 0, KF * scale));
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
        feederPower = Range.clip(newPower, -1, 1);
    }

    /** For telemetry: the power sent to the feeder, its measured speed (0 without an encoder cable) and its current. */
    public String getFeederStatus() {
        double power = feederMotor.getPower();
        if (power == 0) return "OFF";
        DcMotorEx motor = (DcMotorEx) feederMotor;
        return String.format(Locale.US, "ON, power %.2f, speed %.0f, %.1f A", power, motor.getVelocity(), motor.getCurrent(CurrentUnit.AMPS));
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
        this.targetVelocity = targetVelocity;
        shooterMotor.setVelocity(targetVelocity);
    }

    /** Raises the wheel velocity of shots and preFire() by this much until set back to 0. Does not start the wheel. */
    public void setBoost(double velocity){
        this.boost = velocity;
    }

    public void turnShooterOff(){
        this.preFiring = false;
        this.setShooterVelocity(0);
    }

    public double getTargetVelocity(){
        return this.targetVelocity;
    }

    public double getGainScale(){
        return this.gainScale;
    }

    /** Power that the velocity control gives the wheel, calculated from its gains, as the hub does not tell it. */
    public double getWheelPower(){
        if (this.targetVelocity <= 0) return 0;
        double error = this.targetVelocity - this.getLastVelocity();
        return Range.clip(this.gainScale * (KF * this.targetVelocity + KP * error) / 32767, -1, 1);
    }

    /** The latest reading, not averaged. */
    public double getLastVelocity(){
        return this.velocityBuffer[this.velocityBuffer.length - 1];
    }

    public double getVoltage(){
        return batt.getVoltage();
    }

    // Update Shooter State
    public void updateShooter() {
        // Sample once per loop so the average covers 5 loops
        this.updateVelocity();

        if(this.checkFireReadiness()) {
            this.nextPulse = 0;
            this.fireStart = this.shotTimer.seconds() + (this.quickStart ? 0 : ShooterConfig.PRE_FEED_SECONDS);
        }
        // The end of a shot sets its own low power instead
        if(this.isFeeding() && !this.hasRecentlyFired()) this.feed();

        // Set feeder Power and Direction
        if(!this.pulsing) feederMotor.setPower(feederPower * feederDirection * batt.getScale(1));
        // Not while balls are fed, as a change then would disturb the shot
        if(!this.isFiring() || this.isSpinning) this.updateGains();

        if(this.isFiring()) {
            this.setShooterVelocity(nominalShootVel + fireBias + boost);
        } else {
            if(this.isSpinning) {
                // A shot that never got ready must not start feeding later
                this.isSpinning = false;
                this.fireDuration = 0;
            }
            this.setShooterVelocity(this.isPreFiring() ? this.preFireVelocity + boost : 0);
        }

        // Set states
        setShooterState();
        setFeederState();
    }

    /** Keeps the wheel at this velocity until a shot starts or turnShooterOff() is called. */
    public void preFire(double velocity) {
        this.preFireVelocity = velocity;
        this.preFiring = true;
    }

    public boolean isPreFiring() {
        return this.preFiring;
    }

    /** Changes the velocity during a shot. */
    public void setFireBias(double bias) {
        this.fireBias = bias;
    }

    /** While false, a running shot feeds no more balls. */
    public void setFeedAllowed(boolean allowed) {
        this.feedAllowed = allowed;
    }

    public void startFire(double bias, double duration) {
        this.feedAllowed = true;
        this.quickStart = false;
        this.preFiring = false;
        this.fireBias = bias;
        this.fireDuration = duration;
        this.spinUp(bias);
    }

    /**
     * Like startFire(), but feeds as soon as the wheel is within READY_TOLERANCE, without waiting for it to be steady or
     * for PRE_FEED_SECONDS. Only for a wheel that already runs, see preFire().
     */
    public void startQuickFire(double bias, double duration) {
        this.startFire(bias, duration);
        this.quickStart = true;
    }

    /** Ends any shot or pre-fire and stops the feeder. Also stops the wheel. */
    public void stopFire() {
        this.isSpinning = false;
        this.fireDuration = 0;
        this.setFeederPower(0);
        this.turnShooterOff();
    }

    /** While false, a shot that is spinning up waits, except for the auto timeout. */
    public void setBallsSettled(boolean settled) {
        this.ballsSettled = settled;
    }

    /**
     * Runs the feeder during a shot. This starts the pulses and returns right away, so driving and the turret
     * keep running. A background task ends each pulse, because the loop is too long and uneven to do so on
     * time, and the length decides whether exactly one ball is released.
     */
    private void feed() {
        if(!ShooterConfig.PULSE_FEEDER) {
            this.setFeederPower(this.feedAllowed ? ShooterConfig.FEEDER_POWER : 0);
            return;
        }
        this.setFeederPower(ShooterConfig.PULSE_GAP_POWER); // Applies once the pulse has ended
        if(!this.feedAllowed) return;
        if(this.pulsing || this.shotTimer.seconds() - this.fireStart < this.nextPulse) return;

        double length = this.nextPulse == 0 ? ShooterConfig.FIRST_PULSE_SECONDS : ShooterConfig.PULSE_SECONDS;
        this.pulsing = true;
        // Not corrected for the battery, because the pulses were tuned without that
        feederMotor.setPower(ShooterConfig.FEEDER_POWER * feederDirection);
        ThreadPool.getDefaultScheduler().schedule(this::endPulse, Math.round(length * 1000), TimeUnit.MILLISECONDS);
        this.nextPulse = this.shotTimer.seconds() - this.fireStart + length + ShooterConfig.PULSE_GAP_SECONDS;
    }

    /** Runs on a background thread. */
    private void endPulse() {
        try {
            feederMotor.setPower(0);
        } finally {
            this.pulsing = false;
        }
    }

    public boolean hasRecentlyFired() {
        if(this.fireDuration > 0 && !this.isSpinning && Math.abs(this.fireDuration - this.shotTimer.seconds() + this.fireStart) < 0.25){
            this.setFeederPower(ShooterConfig.LOAD_FEEDER_POWER);
            return true;
        }
        return false;
    }

    public boolean isFiring() {
        this.hasRecentlyFired();
        return (this.fireDuration > this.shotTimer.seconds() - this.fireStart);
    }

    public boolean isSpinningUp() {
        return this.isSpinning;
    }

    /** True from the feeder starting to the end of the shot. */
    public boolean isFeeding() {
        return this.isFiring() && !this.isSpinning && this.shotTimer.seconds() >= this.fireStart;
    }

    private void spinUp(double bias) {
        this.setShooterVelocity(nominalShootVel + bias + boost);
        this.steadySince -= shotTimer.seconds(); // A wheel already steady from preFire() need not wait again
        shotTimer.reset();
        this.fireStart = 0;
        this.ballsSettled = true;
        this.setFeederPower(0);
        this.isSpinning = true;
    }

    private boolean checkFireReadiness() {
        double velocity = this.getShooterVelocity();
        double now = this.shotTimer.seconds();
        if (Math.abs(velocity - steadyVelocity) > STEADY_BAND) {
            steadyVelocity = velocity;
            steadySince = now;
        }
        if (!this.isSpinning) return false;

        boolean ready = this.ballsSettled && (this.quickStart || now - steadySince > STEADY_SECONDS)
                && Math.abs(velocity - (nominalShootVel + fireBias + boost)) < ShooterConfig.READY_TOLERANCE;
        // Start early enough that the feeder still starts at the timeout
        boolean timedOut = this.isAuto() && now > this.autoTimeout - ShooterConfig.PRE_FEED_SECONDS;
        if (ready || timedOut) {
            this.isSpinning = false;
            return true;
        }
        return false;
    }
}
