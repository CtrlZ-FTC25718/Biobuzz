package org.firstinspires.ftc.teamcode.shooter;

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
import org.firstinspires.ftc.teamcode.battery.BatteryBuffer;

import java.util.Locale;
import java.util.concurrent.TimeUnit;

/**
 * The flywheel and the feeder, on top of the turret. A shot goes through these steps, see updateShooter():
 * <ol><li>startFire(): the wheel spins up until it is ready, or until {@link ShooterConfig}.AUTO_TIMEOUT in an auto.</li>
 * <li>After ShooterConfig.PRE_FEED_SECONDS the feeder pulses, one ball per pulse.</li>
 * <li>The shot ends after the duration given to startFire(). If a pulse released no ball, there are extra ones, and if the last ball is
 * stuck, the feeder backs up first, see expectBalls() and setBallsSeen().</li></ol>
 * All settings are in ShooterConfig.
 * @author CTRL+Z 25718
 */
public class Shooter extends Turret {
    /** Where a shot is, in this order. NONE is before and after it, WAIT is PRE_FEED_SECONDS. */
    public enum Phase { NONE, SPIN_UP, WAIT, FEED }

    private final DcMotorEx shooterMotor;
    private final DcMotorEx feederMotor;
    private final BatteryBuffer battery;
    private final double nominalVelocity;
    private final boolean isAuto;

    // Wheel. Velocities are in encoder ticks per second
    private final double kP = ShooterConfig.KP, kF = ShooterConfig.KF; // Fixed for the run, so they match what the hub has
    private final double[] velocities = new double[ShooterConfig.VELOCITY_READINGS]; // The latest readings, the newest one last
    private double targetVelocity = 0; // Last one sent to the motor
    private double gainScale = 1; // Battery correction in the current motor gains
    private double boost = 0; // Added to every velocity, also during a shot
    private boolean preFiring = false;
    private double preFireVelocity = 0;
    private double steadyVelocity;
    private double steadySince; // On shotTimer

    // Shot
    private final ElapsedTime shotTimer = new ElapsedTime(); // Restarts with every shot
    private double fireStart = 0; // When the feeder starts, on shotTimer
    private double fireDuration = 0;
    private double fireBias = 0; // Added to nominalVelocity
    private boolean isSpinning = false; // Waiting for the wheel to be ready
    private boolean quickStart = false; // See startQuickFire()
    private boolean ballsSettled = true;

    // Feeder
    private double feederPower = 0;
    private boolean feedAllowed = true; // While false, no new pulse starts
    private double nextPulse = 0; // When the next pulse may start, in seconds after fireStart
    private boolean backingUp = false; // To get the last ball unstuck
    private boolean pushLong = false; // The next pulse, as it comes after backing up
    private double tryEnd = 0; // When backing up and the pulse after it are over. This and backUpEnd are in seconds after fireStart
    private double backUpEnd = 0;
    private volatile boolean pulsing = false; // While true, only endPulse() may change the feeder motor
    private static final double DECIDE_SECONDS = 0.12; // Before the end of a shot: longer than a loop, and the last ball is out
    private final BallTracker balls = new BallTracker(); // Decides on long and extra pulses

    /**
     * @param startAngle Where the turret points right now, in degrees
     * @param nominalVelocity Of the wheel, in ticks per second. Every shot adds its own bias
     * @param isAuto Whether a shot starts after AUTO_TIMEOUT even if the wheel is not ready
     */
    public Shooter(HardwareMap hardwareMap, Telemetry telemetry, Follower follower, double startAngle, double nominalVelocity, boolean isAuto) {
        super(hardwareMap, telemetry, follower, startAngle);
        this.nominalVelocity = nominalVelocity;
        this.isAuto = isAuto;

        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        shooterMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooterMotor.setDirection(DcMotorEx.Direction.REVERSE);
        setGains(1);

        feederMotor = hardwareMap.get(DcMotorEx.class, "feederMotor");
        feederMotor.setDirection(DcMotorEx.Direction.REVERSE);
        feederMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE); // Ends pulses sharply
        feederMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        battery = new BatteryBuffer(hardwareMap);
        updateGains();
    }

    // ---- Starting and ending shots

    /** Spins the wheel up and then feeds for this many seconds. The bias is added to the nominal velocity. */
    public void startFire(double bias, double duration) {
        feedAllowed = true;
        quickStart = false;
        preFiring = false;
        fireBias = bias;
        fireDuration = duration;
        setShooterVelocity(getFireVelocity());

        steadySince -= shotTimer.seconds(); // A wheel already steady from preFire() need not wait again
        shotTimer.reset();
        fireStart = 0;
        ballsSettled = true;
        balls.startShot();
        backingUp = false;
        pushLong = false;
        tryEnd = 0;
        setFeederPower(0);
        isSpinning = true;
    }

    /**
     * Like startFire(), but feeds as soon as the wheel is near its velocity, without waiting for it to be steady or for
     * PRE_FEED_SECONDS. Only for a wheel that already runs, see preFire().
     */
    public void startQuickFire(double bias, double duration) {
        startFire(bias, duration);
        quickStart = true;
    }

    /** Keeps the wheel at this velocity until a shot starts or turnShooterOff() is called. */
    public void preFire(double velocity) {
        preFireVelocity = velocity;
        preFiring = true;
    }

    /** Ends any shot or preFire(), and stops the feeder and the wheel. */
    public void stopFire() {
        isSpinning = false;
        fireDuration = 0;
        setFeederPower(0);
        turnShooterOff();
    }

    /** Lets the wheel run out. Does not touch the feeder. */
    public void turnShooterOff() {
        preFiring = false;
        setShooterVelocity(0);
    }

    // ---- Settings that also change a running shot

    /**
     * Changes the velocity of the present shot.
     * @param bias Ticks per second, added to the nominal velocity
     */
    public void setFireBias(double bias) {
        fireBias = bias;
    }

    /** Raises the velocity of shots and preFire() by this much until set back to 0. Does not start the wheel. */
    public void setBoost(double velocity) {
        boost = velocity;
    }

    /**
     * Tells the present shot how many balls it has to fire. If the wheel has lost speed fewer times by the end of the shot, it goes
     * on for up to MAX_EXTRA_PULSES.
     */
    public void expectBalls(int count) {
        balls.expectBalls(count);
    }

    /**
     * Tells in every loop whether the sensors see any ball. Without one, pulses are LAST_PULSE_SECONDS long, and a shot does not end
     * before the wheel has lost speed to the last ball, or one such pulse is over. Not needed if that is not known.
     */
    public void setBallsSeen(boolean seen) {
        balls.setBallsSeen(seen);
    }

    /** While false, a running shot feeds no more balls. */
    public void setFeedAllowed(boolean allowed) {
        feedAllowed = allowed;
    }

    /** While false, a shot that is spinning up waits, except for the auto timeout. */
    public void setBallsSettled(boolean settled) {
        ballsSettled = settled;
    }

    /** Takes effect in updateShooter(). */
    public void setFeederPower(double power) {
        feederPower = Range.clip(power, -1, 1);
    }

    /** Takes effect right away, but updateShooter() sets the velocity again. */
    public void setShooterVelocity(double velocity) {
        targetVelocity = velocity;
        shooterMotor.setVelocity(velocity);
    }

    // ---- Once per loop

    /** Runs the feeder and moves on to the next phase. Call once per loop. */
    public void updateShooter() {
        readVelocity();
        updateSteadiness();
        if (isSpinning && isReadyToFeed()) startFeeding();
        if (isFeeding()) {
            addPulseIfNeeded();
            updateBackUp();
        } else {
            backingUp = false;
        }
        if (backingUp) setFeederPower(-ShooterConfig.FEEDER_POWER);
        else if (isNearShotEnd() && (isFiring() || feederPower >= 0)) setFeederPower(ShooterConfig.LOAD_FEEDER_POWER); // No more pulses
        else if (isFeeding()) feed();
        if (!pulsing) feederMotor.setPower(feederPower * battery.getScale(1));
        // Not while balls are fed, as a change then would disturb the shot
        if (!isFiring() || isSpinning) updateGains();
        updateWheel();
    }

    private void readVelocity() {
        System.arraycopy(velocities, 1, velocities, 0, velocities.length - 1);
        velocities[velocities.length - 1] = shooterMotor.getVelocity();
    }

    private void updateSteadiness() {
        double velocity = getShooterVelocity();
        if (Math.abs(velocity - steadyVelocity) > ShooterConfig.STEADY_BAND) {
            steadyVelocity = velocity;
            steadySince = shotTimer.seconds();
        }
    }

    private boolean isReadyToFeed() {
        double now = shotTimer.seconds();
        // Early enough that the feeder still starts at the timeout
        boolean timedOut = isAuto && now > ShooterConfig.AUTO_TIMEOUT - ShooterConfig.PRE_FEED_SECONDS;
        boolean steady = quickStart || now - steadySince > ShooterConfig.STEADY_SECONDS;
        boolean fast = Math.abs(getShooterVelocity() - getFireVelocity()) < ShooterConfig.READY_TOLERANCE;
        return timedOut || ballsSettled && steady && fast;
    }

    private void startFeeding() {
        isSpinning = false;
        nextPulse = 0;
        balls.startFeeding();
        fireStart = shotTimer.seconds() + (quickStart ? 0 : ShooterConfig.PRE_FEED_SECONDS);
    }

    /**
     * Starts a feeder pulse if it is time for one, and returns right away. A background task ends the pulse, because the
     * loop is too slow and uneven to do so on time, and the length decides whether exactly one ball is released.
     */
    private void feed() {
        if (!ShooterConfig.PULSE_FEEDER) {
            setFeederPower(feedAllowed ? ShooterConfig.FEEDER_POWER : 0);
            return;
        }
        setFeederPower(ShooterConfig.PULSE_GAP_POWER); // Applies once the pulse has ended
        if (!feedAllowed || pulsing || getFeedingTime() < nextPulse) return;

        double length = getPulseLength();
        pulsing = true;
        feederMotor.setPower(ShooterConfig.FEEDER_POWER); // Tuned without battery correction
        ThreadPool.getDefaultScheduler().schedule(this::endPulse, Math.round(length * 1000), TimeUnit.MILLISECONDS);
        nextPulse = getFeedingTime() + length + ShooterConfig.PULSE_GAP_SECONDS;
    }

    private double getPulseLength() {
        boolean isLast = balls.isLastBall();
        if (isLast || pushLong) {
            balls.countLastPulse();
            pushLong = false;
            return ShooterConfig.LAST_PULSE_SECONDS;
        }
        return nextPulse == 0 ? ShooterConfig.FIRST_PULSE_SECONDS : ShooterConfig.PULSE_SECONDS;
    }

    /**
     * If even a long pulse left the last ball between the sensors and the wheel, runs the feeder backward until a sensor sees it. A long
     * pulse follows, and the shot lasts long enough for it. If no sensor sees a ball, there is none, and the shot ends.
     */
    private void updateBackUp() {
        double now = getFeedingTime();
        boolean pulseOver = !pulsing && now > nextPulse - ShooterConfig.PULSE_GAP_SECONDS + DECIDE_SECONDS;
        boolean enabled = ShooterConfig.PULSE_FEEDER && ShooterConfig.BACK_UP_SECONDS > 0 && feedAllowed;
        if (!backingUp && !pushLong && enabled && pulseOver && balls.isLastBallStuck()) {
            backingUp = true;
            balls.countBackUp();
            backUpEnd = now + ShooterConfig.BACK_UP_SECONDS;
            tryEnd = backUpEnd + ShooterConfig.LAST_PULSE_SECONDS + 2 * DECIDE_SECONDS;
            fireDuration = Math.max(fireDuration, tryEnd + ShooterConfig.SHOT_END_SECONDS);
        } else if (backingUp && balls.isBallSeenNow()) {
            backingUp = false;
            pushLong = true;
            nextPulse = now;
        } else if (backingUp && now > backUpEnd) {
            backingUp = false;
            balls.setDeadZoneEmpty();
            tryEnd = now;
            fireDuration = now + ShooterConfig.SHOT_END_SECONDS;
            nextPulse = fireDuration;
        }
    }

    /** At the end of a shot: makes it long enough for one more pulse if a ball is still missing. */
    private void addPulseIfNeeded() {
        balls.update(getLastVelocity(), targetVelocity);
        if (fireDuration - getFeedingTime() > DECIDE_SECONDS || !isMissingBalls()) return;
        balls.countExtraPulse();
        double start = Math.max(nextPulse, getFeedingTime());
        // Long enough to see after the pulse whether the ball is stuck, see updateBackUp()
        fireDuration = start + 2 * DECIDE_SECONDS + Math.max(ShooterConfig.SHOT_END_SECONDS, ShooterConfig.LAST_PULSE_SECONDS);
    }

    /** Runs on a background thread. */
    private void endPulse() {
        try {
            feederMotor.setPower(0);
        } finally {
            pulsing = false;
        }
    }

    private void updateWheel() {
        if (isFiring()) {
            setShooterVelocity(getFireVelocity());
            return;
        }
        if (isSpinning) { // A shot that never got ready must not start feeding later
            isSpinning = false;
            fireDuration = 0;
        }
        setShooterVelocity(preFiring ? preFireVelocity + boost : 0);
    }

    /** Matches the gains to the battery, so that the same error gives the same motor voltage as in tuning. */
    private void updateGains() {
        double scale = battery.getScale(ShooterConfig.MAX_GAIN_SCALE);
        if (Math.abs(scale - gainScale) < 0.01) return; // Each change is a slow write to the hub
        gainScale = scale;
        setGains(scale);
    }

    private void setGains(double scale) {
        shooterMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(kP * scale, 0, 0, kF * scale));
    }

    // ---- State of the shot

    /** True from startFire() to the end of the shot. */
    public boolean isFiring() {
        return fireDuration > getFeedingTime();
    }

    /** Where the present shot is. */
    public Phase getPhase() {
        if (!isFiring()) return Phase.NONE;
        if (isSpinning) return Phase.SPIN_UP;
        return shotTimer.seconds() < fireStart ? Phase.WAIT : Phase.FEED;
    }

    /** Whether the feeder pulses right now. */
    public boolean isFeeding() {
        return getPhase() == Phase.FEED;
    }

    /** Whether a ball seems to be left that the sensors do not see, and there can still be an extra pulse. */
    public boolean isMissingBalls() {
        return isFeeding() && getFeedingTime() < tryEnd || balls.isMissingBalls();
    }

    /** Whether the feeder runs backward to get the last ball unstuck. The back intake should too. */
    public boolean isBackingUp() {
        return backingUp;
    }

    /** Whether a ball seems to be between the sensors and the wheel: the sensors are empty, but the wheel has not lost speed since. */
    public boolean isBallInDeadZone() {
        return balls.isInDeadZone();
    }

    /** How many times the feeder backed up in the present or last shot. */
    public int getBackUps() {
        return balls.getBackUps();
    }

    /** How many balls the present or last shot has fired, by the speed of the wheel. */
    public int getFiredBalls() {
        return balls.getFiredBalls();
    }

    /** How many extra pulses the present or last shot needed. */
    public int getExtraPulses() {
        return balls.getExtraPulses();
    }

    /** From SHOT_END_SECONDS before the end of a shot until as long after it. */
    public boolean isNearShotEnd() {
        boolean fed = fireDuration > 0 && !isSpinning;
        return fed && Math.abs(fireDuration - shotTimer.seconds() + fireStart) < ShooterConfig.SHOT_END_SECONDS;
    }

    /** Whether the wheel runs without a shot, see preFire(). */
    public boolean isPreFiring() {
        return preFiring;
    }

    /** Seconds since the feeder started. Below 0 before that. */
    private double getFeedingTime() {
        return shotTimer.seconds() - fireStart;
    }

    // ---- Measurements

    private double getFireVelocity() {
        return nominalVelocity + fireBias + boost;
    }

    /** The average of the latest readings. */
    public double getShooterVelocity() {
        double sum = 0;
        for (double velocity : velocities) sum += velocity;
        return sum / velocities.length;
    }

    /** The latest reading, not averaged. */
    public double getLastVelocity() {
        return velocities[velocities.length - 1];
    }

    /** The velocity last asked for, in ticks per second. 0 while the wheel is off. */
    public double getTargetVelocity() {
        return targetVelocity;
    }

    /** How much the battery correction raises the gains of the wheel right now. 1 is normal. */
    public double getGainScale() {
        return gainScale;
    }

    /** Power that the velocity control gives the wheel, calculated from its gains, as the hub does not tell it. */
    public double getWheelPower() {
        if (targetVelocity <= 0) return 0;
        double error = targetVelocity - getLastVelocity();
        return Range.clip(gainScale * (kF * targetVelocity + kP * error) / 32767, -1, 1);
    }

    /** The battery voltage that the correction uses. */
    public double getVoltage() {
        return battery.getVoltage();
    }

    /** For telemetry: the power sent to the feeder, its speed (0 without an encoder cable) and its current. */
    public String getFeederStatus() {
        double power = feederMotor.getPower();
        if (power == 0) return "OFF";
        return String.format(Locale.US, "ON, power %.2f, speed %.0f, %.1f A", power, feederMotor.getVelocity(), feederMotor.getCurrent(CurrentUnit.AMPS));
    }
}
