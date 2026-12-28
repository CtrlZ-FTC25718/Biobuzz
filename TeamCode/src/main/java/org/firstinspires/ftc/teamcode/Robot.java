package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Locale;

public class Robot {

    private final HardwareMap hardwareMap;

    // Subsystems
    // Package-Protected Visibility for the following fields
    final Intake intake;
    final Shooter shooter;
    final GameStatus situation;
    final Follower follower;
    final FlowerIntake flowerIntake;

    // State Variables
    private GameState gameState;
    private boolean feedBlock = false;
    private int ballState = 0;
    private boolean preloaded = true; // Use the given ball count until the sensors see a ball or a shot ends
    private double bias = 0;
    private boolean shooting = false;
    private boolean ballsSeen = false; // Whether the sensors saw a ball while feeding this shot
    private final ElapsedTime shotTimer = new ElapsedTime(); // Time since shoot()
    private final ElapsedTime emptyTimer = new ElapsedTime(); // Time since a ball was last seen while feeding

    // Logging
    private static final double logSeconds = 0.05;
    private final RunLog runLog = new RunLog("event,gameState,x,y,heading,turret,balls,intake,shooting,feeding,wheel,volts," + GameStatus.LOG_HEADER);
    private final ElapsedTime logTimer = new ElapsedTime();
    private String lastLogTags = "";
    private GameState lastLogState;
    private int snapshotCount = 0;

    // Geometric Variables
    private static final double[] redSouthPos = new double[]{60, 56};
    private static final double[] redNorthPos = new double[]{60, 88};
    private static final double[] blueSouthPos = new double[]{84, 56};
    private static final double[] blueNorthPos = new double[]{84, 88};

    // Game Constants
    private final String color;
    private static final double maxSettleTime = 1.5; // A flickering sensor must not hold up a shot for longer
    private static final double emptyTime = 0.5; // Longer than the time from one feeder pulse to the next
    private final double startAngle;
    private final double timeout = 2.0;

    public Robot(HardwareMap hardwareMap, Telemetry telemetry, Follower follower, String color, double turretStartAngle, int ballCount, boolean isAuto) {
        this.hardwareMap = hardwareMap;
        this.follower = follower;
        this.color = color;
        this.intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap, telemetry, follower, turretStartAngle, ShooterConfig.TARGET_VELOCITY, isAuto);
        this.flowerIntake = new FlowerIntake(hardwareMap);
        this.situation = new GameStatus(hardwareMap, color);
        this.ballState = ballCount;
        this.startAngle = turretStartAngle;
        if (isAuto) {
            shooter.setAutoTimeout(timeout);
        }
        logEvent("init; " + color + "; " + situation.getSetup());
    }

    // "Front End"
    public void shoot(String mode) {

        intake.setIntakeOn(false); // update() runs the back one when needed
        shotTimer.reset();
        shooting = true;
        ballsSeen = false;
        shooter.startFire(bias, ShooterConfig.FEED_SECONDS);
        logEvent("shoot");

    }

    public void preShoot() {

        shooter.preFire(ShooterConfig.TARGET_VELOCITY);

    }

    public void intake() {
        if (shooting) return; // New balls would be fired along with the current ones
        this.intake.setIntakeOn(true);
        if (!feedBlock) {
            this.shooter.setFeederPower(ShooterConfig.LOAD_FEEDER_POWER);// Low power to feed ball in the slot
        }
    }

    /** Turns off the intake and the flywheel. Does not affect driving or the turret. */
    public void stop() {
        shooting = false;
        intake.setIntakeOn(false);
        shooter.stopFire();
    }

    /** True from shoot() until the shot has ended. */
    public boolean isShooting() {
        return shooting;
    }

    public boolean isFull() {
        return intake.isIntakeFull();
    }

    /** Whether the front intake is told to run. It stops by itself when full. */
    public boolean isIntakeOn() {
        return intake.getIntakeFrontState() && !intake.isIntakeFull();
    }

    /** How many balls the sensors see right now. */
    public int getSeenBalls() {
        return intake.getBallCount();
    }

    /** The last state seen by the camera or set, or null if there is none yet. */
    public GameState getGameState() {
        return gameState;
    }

    public boolean isCameraConnected() {
        return situation.isConnected();
    }

    /** Looks for tags without moving anything. For init, to see before the start whether a tip can be detected. */
    public void checkCamera() {
        situation.update(follower.pose(), shooter.getState());
    }

    /** For telemetry: what the camera sees, or why it sees nothing. */
    public String getVisibleTags() {
        return situation.getSummary();
    }

    /** Sets the state to assume until the camera sees a tag, so the turret can aim right away. */
    public void setGameState(GameState newState) {
        gameState = newState;
    }

    /** Adds a row to the run log, and saves what the camera sees at that moment. */
    public void logEvent(String event) {
        writeLog(event);
        situation.saveSnapshot("run" + (snapshotCount++) + "_" + event.replaceAll("[^A-Za-z0-9]+", "_").substring(0, Math.min(12, event.replaceAll("[^A-Za-z0-9]+", "_").length())));
    }

    private void writeLog(String event) {
        logTimer.reset();
        Pose pose = follower.pose();
        runLog.write(String.format(Locale.US, "%s,%s,%.2f,%.2f,%.1f,%.1f,%d,%b,%b,%b,%.0f,%.2f,%s",
                event.replaceAll("[,\\r\\n]+", ";"), gameState, pose.x(), pose.y(), Math.toDegrees(pose.heading()),
                Math.toDegrees(shooter.getState()), ballState, isIntakeOn(), shooting, shooter.isFeeding(),
                shooter.getShooterVelocity(), shooter.getVoltage(), situation.getLogRow(pose)));
    }

    /** Logs regularly, and right away when the tags or the game state change. */
    private void updateLog() {
        String tags = situation.getDetected().toString();
        if (gameState != lastLogState) {
            logEvent("state " + lastLogState + " to " + gameState);
        } else if (!tags.equals(lastLogTags) || logTimer.seconds() > logSeconds) {
            writeLog("");
        }
        lastLogTags = tags;
        lastLogState = gameState;
    }

    /** Call from the OpMode's stop(). */
    public void close() {
        runLog.close();
        situation.close();
    }

    private void computeBias() {
        Pose pose = follower.pose();
        double[] target = shooter.getTarget();
        double dx = target[0] - pose.x();
        double dy = target[1] - pose.y();
        double distance = Math.sqrt(dx * dx + dy * dy);
        double rel_angle = Math.abs(this.startAngle - shooter.getState());
        double voltage = shooter.getVoltage();

        // Apply Formula:

        bias = 0.0;
    }

    // "Back End"

    /**
     * Runs the back intake during a shot. The front one stays off.
     * Spin-up: moves the balls into place while the wheel speeds up, so it rarely costs extra time.
     * Feeding: runs until the balls are gone.
     */
    private void updateShot() {
        if (!shooting) return;
        if (!shooter.isFiring()) {
            shooting = false;
            intake.setIntakeOn(false);
        } else if (shooter.isSpinningUp()) {
            boolean settled = intake.isSettled(ShooterConfig.LOAD_SETTLE_SECONDS)
                    || shotTimer.seconds() > maxSettleTime;
            shooter.setBallsSettled(settled);
            intake.setIntakeBackState(!settled);
            // The wheel is spinning, so never push a ball that is already in the slot
            boolean slotFree = !feedBlock && !intake.isBall1InSlot();
            shooter.setFeederPower(!settled && slotFree ? ShooterConfig.LOAD_FEEDER_POWER : 0);
        } else if (!shooter.isFeeding()) {
            intake.setIntakeBackState(false); // Waiting for PRE_FEED_SECONDS
            shooter.setFeederPower(0);
        } else {
            if (intake.getBallCount() > 0) {
                ballsSeen = true;
                emptyTimer.reset();
            }
            boolean empty = ballsSeen && emptyTimer.seconds() > emptyTime;
            intake.setIntakeBackState(!empty);
        }
    }

    public void flowerUp(){
        flowerIntake.flowerUp();
    }

    public void flowerDown(){
        flowerIntake.flowerDown();
    }

    public void update() {
        follower.update();
        updateShot();
        intake.updateIntake();

        // Keep the last known state while the camera can't tell
        GameState detected = situation.update(follower.pose(), shooter.getState());
        if (detected != null) {
            gameState = detected;
        }

        int seenBalls = intake.getBallCount();
        if (seenBalls > 0 || shooter.hasRecentlyFired()) {
            preloaded = false;
        }
        if (!preloaded) {
            ballState = seenBalls;
        }

        if(gameState == null) {
            shooter.setMode("Hold");
            shooter.setHold(180);
        } else {
            shooter.setMode("Track");
            if (color.equals("Red")) {
                double[] target = (gameState == GameState.RED_SOUTH) ? redSouthPos : redNorthPos;
                shooter.setTarget(target);
            } else {
                double[] target = (gameState == GameState.BLUE_SOUTH) ? blueSouthPos : blueNorthPos;
                shooter.setTarget(target);
            }
        }

        shooter.track();

        // Stop the feeder while the intake is off, or once a ball is in the slot until the next shot
        if (shooter.hasRecentlyFired()) {
            feedBlock = false;
        } else if (!shooter.isFiring()) {
            if (intake.getIntakeBackState() && intake.isBall1InSlot()) {
                feedBlock = true;
            }
            if (feedBlock || !intake.getIntakeBackState()) {
                shooter.setFeederPower(0);
            }
        }

        shooter.updateShooter();
        updateLog();
        computeBias();
    }

}