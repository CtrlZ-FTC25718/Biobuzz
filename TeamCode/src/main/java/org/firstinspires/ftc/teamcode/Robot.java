package org.firstinspires.ftc.teamcode;

import android.os.Environment;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Scanner;

public class Robot {

    private final HardwareMap hardwareMap;

    // Subsystems
    // Package-Protected Visibility for the following fields
    final Intake intake;
    final Shooter shooter;
    final GameStatus situation;
    final Follower follower;
    final FlowerIntake flowerIntake;
    final RGBIndicators indicators;

    // State Variables
    private GameState gameState;
    private boolean tracking = true;
    private boolean flowerIsDown = false;
    private boolean slotLoaded = false; // Whether the first slot had a ball in the last loop
    private boolean preShootLoaded = false; // Keep the wheel ready for the balls that are loaded
    private boolean preShootByBall = false; // Whether a ball started the wheel, not preShoot()
    private boolean seesHiveState = false; // Whether the camera could tell the state in the last loop
    private boolean ran = false; // Whether update() was called, so the run was started
    private boolean ended = false;
    private int ballState = 0;
    private boolean preloaded = true; // Use the given ball count until the sensors see a ball or a shot ends
    private double bias = 0; // Added to the nominal wheel velocity
    private boolean velocityByDistance = false;
    private final double nominalVelocity = ShooterConfig.TARGET_VELOCITY; // Shooter also only reads it once
    private boolean shooting = false;
    private boolean collecting = false; // Whether this shot also takes in balls, see shootWhileCollecting()
    private boolean feederReversed = false; // Whether the feeder also runs backward while the back intake does
    private boolean loadedBefore = false; // Whether the balls had time to get into place before this shot, see shootLoaded()
    private boolean ballsSeen = false; // Whether the sensors saw a ball while feeding this shot
    private final ElapsedTime shotTimer = new ElapsedTime(); // Time since shoot()
    private final ElapsedTime emptyTimer = new ElapsedTime(); // Time since a ball was last seen while feeding

    // Logging
    private static final double logSeconds = 0.05;
    private final RunLog runLog = new RunLog("RunLog", "event,gameState,x,y,heading,turret,balls,intake,shooting,feeding,wheel,volts," + GameStatus.LOG_HEADER);
    private final ElapsedTime logTimer = new ElapsedTime();
    private String lastLogTags = "";
    private GameState lastLogState;
    private int snapshotCount = 0;
    private final BatteryLog batteryLog; // Null when it is turned off
    private String task; // The last event from the OpMode

    // Battery model
    private static final String[] driveNames = {"leftFront", "rightFront", "leftRear", "rightRear"}; // As in BatteryModel.getLoads()
    private final DcMotorEx[] driveMotors = new DcMotorEx[driveNames.length];
    private final DcMotorEx feederMotor, intakeFrontMotor, intakeBackMotor;
    private final VoltageSensor voltageSensor;
    private final BatteryModel batteryModel;
    private final ElapsedTime modelTimer = new ElapsedTime(); // Time since the model last saw the voltage
    private double expectedVoltage = Double.NaN; // By the model, before it saw the reading

    // Geometric Variables
    private static final double[] redSouthPos = new double[]{60, 56};
    private static final double[] redNorthPos = new double[]{60, 88};
    private static final double[] blueSouthPos = new double[]{84, 56};
    private static final double[] blueNorthPos = new double[]{84, 88};
    private static final double southOpeningY = 61.8, northOpeningY = 82.2; // Middle of the opening of a raised cell

    // Game Constants
    private final String color;
    private final boolean isAuto;
    private static final double maxSettleTime = 1.5; // A flickering sensor must not hold up a shot for longer
    private static final double collectShotSeconds = 30; // Longer than it is ever used, as stop() ends it
    private static final double goneTime = 0.2; // The last ball leaves the wheel within 0.1 s of the sensors
    private static final double emptyTime = 0.5; // Longer than the time from one feeder pulse to the next
    private static final double shootRange = 25; // Degrees the turret may be from the back of the robot for purple lights
    private static final double tile = 24, fieldCenter = 72; // Inches
    // Size of the robot, in inches from its odometry center
    static final double FRONT = 10, BACK = 8, SIDE = 8.625;
    static final double FLOWER_REACH = 9; // How far the flower intake sticks out past the front when down, about
    private static final double flowerUpTime = 0.5; // Seconds until it is really up

    // Sides of the hive that no part of the robot may touch: x, first y, last y
    private static final double[][] hiveLines = {{48, 52, 92}, {96, 52, 92}};
    private static final double lineMargin = 1.5; // Inches kept free, as the position is never exact
    private static final double cornerMargin = 0; // More inches kept free around the ends of the lines, the four corners of the hive
    private static final double slowDown = 4; // Allowed speed toward a line, in in/s for each inch left
    private static final double maxBraking = 100; // in/s^2, limits the allowed speed farther away
    private static final double lostOverlap = 3; // The robot can't be this far into a line, so the position is wrong
    private static final double brakeGain = 2; // How hard it brakes when it is faster than allowed
    private static final double driveDelay = 0.08; // Seconds until a command has an effect
    private static final double maxForward = 69, maxStrafe = 54, maxTurn = 6; // in/s and rad/s at full power
    private boolean slowedByHive = false;
    private boolean flowerMoved = false; // Whether the flower intake was ever down
    private final ElapsedTime flowerTimer = new ElapsedTime(); // Time since flowerUp()

    private final double startAngle;
    private final double timeout = 2.0;

    public Robot(HardwareMap hardwareMap, Telemetry telemetry, Follower follower, String color, double turretStartAngle, int ballCount, boolean isAuto) {
        this.hardwareMap = hardwareMap;
        this.follower = follower;
        this.color = color;
        this.isAuto = isAuto;
        this.intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap, telemetry, follower, turretStartAngle, ShooterConfig.TARGET_VELOCITY, isAuto);
        this.flowerIntake = new FlowerIntake(hardwareMap);
        this.indicators = new RGBIndicators(hardwareMap, intake);
        showBalls();
        this.situation = new GameStatus(hardwareMap, color);
        this.ballState = ballCount;
        this.startAngle = turretStartAngle;
        if (isAuto) {
            shooter.setAutoTimeout(timeout);
        }
        this.task = isAuto ? "INIT" : "TELEOP";
        this.batteryLog = BatteryLog.ENABLED ? new BatteryLog(hardwareMap) : null;
        if (batteryLog != null) batteryLog.sample(shooter); // The battery at rest

        for (int i = 0; i < driveNames.length; i++) driveMotors[i] = hardwareMap.get(DcMotorEx.class, driveNames[i]);
        feederMotor = hardwareMap.get(DcMotorEx.class, "feederMotor");
        intakeFrontMotor = hardwareMap.get(DcMotorEx.class, "intakeMotorFront");
        intakeBackMotor = hardwareMap.get(DcMotorEx.class, "intakeMotorBack");
        voltageSensor = hardwareMap.get(VoltageSensor.class, "PenguinHub2");
        batteryModel = new BatteryModel(voltageSensor.getVoltage());
        writeBatteryLog();
        recordEvent("init; " + color + "; " + situation.getSetup());
    }

    // "Front End"
    public void shoot(String mode) {

        intake.setIntakeOn(false); // update() runs the back one when needed
        shotTimer.reset();
        shooting = true;
        collecting = false;
        loadedBefore = false;
        ballsSeen = false;
        preShootLoaded = false;
        preShootByBall = false;
        computeBias();
        shooter.startFire(bias, ShooterConfig.FEED_SECONDS);
        recordEvent(String.format(Locale.US, "shoot at %.0f", nominalVelocity + bias));

    }

    /** Like shoot(), but does not wait for the balls to settle if one is in the first slot. For after a drive with the intake on. */
    public void shootLoaded() {
        shoot("Loaded");
        loadedBefore = true;
    }

    /** Whether the balls of this shot are gone. It goes on for a moment, in case the sensors missed one. */
    public boolean isShotEmpty() {
        return shooting && !collecting && ballsSeen && emptyTimer.seconds() > goneTime;
    }

    /** Takes balls in and shoots each one right away, until stop(). Call preShoot() well before, so that the first is not late. */
    public void shootWhileCollecting() {
        shoot("Collect");
        collecting = true;
        intake.setIntakeFrontDirection(1);
        intake.setIntakeBackDirection(1);
        shooter.startQuickFire(bias, collectShotSeconds);
    }

    /** Spins the wheel up until shoot() or stopPreShoot(), with or without balls. A ball in the first slot also does this. */
    public void preShoot() {

        shooter.preFire(ShooterConfig.TARGET_VELOCITY + bias);
        preShootByBall = false;

    }

    /** Turns the wheel off until preShoot() or the next ball that reaches the first slot. */
    public void stopPreShoot() {
        preShootLoaded = false;
        preShootByBall = false;
        shooter.turnShooterOff();
    }

    public boolean isPreShooting() {
        return shooter.isPreFiring();
    }

    /** Raises the wheel velocity by ShooterConfig.BOOST_VELOCITY, also during a shot. Does not start the wheel. */
    public void setBoost(boolean boost) {
        shooter.setBoost(boost ? ShooterConfig.BOOST_VELOCITY : 0);
    }

    /** Takes balls in. Also ends any rejecting or reversing. */
    public void intake() {
        if (shooting) return; // New balls would be fired along with the current ones
        intake.setIntakeFrontDirection(1);
        intake.setIntakeBackDirection(1);
        this.intake.setIntakeOn(true); // update() runs the feeder
    }

    /** Keeps the balls it has and pushes others out: the back intake stops and the front one runs backward. */
    public void rejectBalls() {
        if (shooting) return; // The shot needs the back one
        intake.setIntakeBackState(false);
        rejectFrontIntake();
    }

    /** Runs both intakes backward. Set the directions back to 1 afterwards. Not during a shot, which needs the back one. */
    public void reverseIntake() {
        if (shooting) return;
        intake.setIntakeFrontDirection(-1);
        intake.setIntakeBackDirection(-1);
        intake.setIntakeOn(true);
        feederReversed = false;
    }

    /** Runs both intakes and the feeder backward. Set the directions back to 1 afterwards. Not during a shot. */
    public void reverseIntakeAndFeeder() {
        if (shooting) return;
        reverseIntake();
        feederReversed = true; // update() runs the feeder
    }

    /** Runs only the front intake backward, to push balls out. Set its direction back to 1 afterwards. */
    public void rejectFrontIntake() {
        intake.setIntakeFrontDirection(-1);
        intake.setIntakeFrontState(true);
    }

    /** Turns off the intake and the flywheel. Does not affect driving or the turret. */
    public void stop() {
        shooting = false;
        collecting = false;
        intake.setIntakeOn(false);
        preShootLoaded = false;
        preShootByBall = false;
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

    /** Whether the camera can tell right now which side is up. If not, getGameState() is from earlier. */
    public boolean seesHiveState() {
        return seesHiveState;
    }

    /** Whether the hive seems to have tipped away from the robot, also while driving. See GameStatus.seesTip(). */
    public boolean seesTip() {
        return situation.seesTip();
    }

    public boolean isCameraConnected() {
        return situation.isConnected();
    }

    /** Looks for tags without moving anything. For init, to see before the start whether a tip can be detected. */
    public void checkCamera() {
        situation.update(follower.pose(), shooter.getState());
    }

    /** Reads the ball sensors and sets the lights, without moving anything. For init, as update() does it afterwards. */
    public void showBalls() {
        intake.updateBallCount();
        indicators.updateIndicators(false);
    }

    /** For telemetry: what the camera sees, or why it sees nothing. */
    public String getVisibleTags() {
        return situation.getSummary();
    }

    /** Sets the state to assume until the camera sees a tag, so the turret can aim right away. */
    public void setGameState(GameState newState) {
        gameState = newState;
    }

    /** Degrees from the turret to the back of the robot (180), -180 to 180. The turret itself counts the back as -180. */
    public double getTurretOffset() {
        return Math.toDegrees(Math.IEEEremainder(shooter.getState() - Math.PI, 2 * Math.PI));
    }

    /** Whether the turret is near the back of the robot and the robot is in front of the hive. Only a hint for the lights. */
    public boolean canShoot() {
        return Math.abs(getTurretOffset()) <= shootRange && inFrontOfHive();
    }

    /** Whether the center of the robot is in the 2 by 2 tiles north or south of the hive. */
    private boolean inFrontOfHive() {
        Pose pose = follower.pose();
        return Math.abs(pose.x() - fieldCenter) <= tile && Math.abs(pose.y() - fieldCenter) >= tile;
    }

    /** False holds the turret at 180 degrees, the back of the robot. */
    public void setTracking(boolean tracking) {
        this.tracking = tracking;
    }

    /** Adds a row to the run log, and saves what the camera sees at that moment. Also names the task in the battery log. */
    public void logEvent(String event) {
        task = event;
        recordEvent(event);
    }

    private void recordEvent(String event) {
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

    /** Compares the model with the voltage under the commands of the last loop. Call before any new command. */
    private void updateBatteryModel() {
        double voltage = batteryLog != null ? batteryLog.getVoltage() : voltageSensor.getVoltage();
        double[] loads = getLoads();
        expectedVoltage = batteryModel.predict(loads);
        batteryModel.updateBase(voltage, loads, modelTimer.seconds());
        modelTimer.reset();
        BatteryBuffer.setPrediction(batteryModel.predict(loads));
    }

    /** What the motors do right now, for the battery model. The powers are the last ones sent, which the SDK remembers. */
    private double[] getLoads() {
        double[] drive = new double[driveMotors.length];
        for (int i = 0; i < drive.length; i++) drive[i] = driveMotors[i].getPower();
        Velocity speed = follower.velocity();
        double cos = Math.cos(follower.pose().heading()), sin = Math.sin(follower.pose().heading());
        return BatteryModel.getLoads(drive, speed.vx * cos + speed.vy * sin, speed.vy * cos - speed.vx * sin, speed.omega,
                shooter.getWheelPower(), shooter.getLastVelocity(),
                feederMotor.getPower(), intakeFrontMotor.getPower(), intakeBackMotor.getPower(), shooter.getCommand());
    }

    private void writeBatteryLog() {
        if (batteryLog == null) return;
        batteryLog.write(follower.velocity(), follower.pose().heading(), shooter.getState(), flowerIntake.getPosition(),
                intake.getBallCount(), shooting, shooter.isFeeding(), task,
                expectedVoltage, batteryModel.getBase());
    }

    /** Logs regularly, and right away when the tags or the game state change. */
    private void updateLog() {
        String tags = situation.getDetected().toString();
        if (gameState != lastLogState) {
            recordEvent("state " + lastLogState + " to " + gameState);
        } else if (!tags.equals(lastLogTags) || logTimer.seconds() > logSeconds) {
            writeLog("");
        }
        lastLogTags = tags;
        lastLogState = gameState;
    }

    /** A place the robot will check for a tip from without having been there before. */
    public void expectTagsAt(Pose pose) {
        situation.expectTagsAt(pose);
    }

    /** Call from the OpMode's stop(). */
    public void close() {
        runLog.close();
        if (batteryLog != null) batteryLog.close();
        situation.close();
    }

    /** Sets the wheel velocity by the distance to the hive, see ShooterConfig.getVelocity(). Off by default. */
    public void setVelocityByDistance(boolean on) {
        velocityByDistance = on;
        computeBias();
    }

    private void computeBias() {
        bias = 0.0;
        if (!velocityByDistance || gameState == null) return;

        boolean south = gameState == GameState.RED_SOUTH || gameState == GameState.BLUE_SOUTH;
        double x = color.equals("Red") ? redSouthPos[0] : blueSouthPos[0];
        Pose pose = follower.pose();
        double distance = Math.hypot(x - pose.x(), (south ? southOpeningY : northOpeningY) - pose.y());
        if (Double.isFinite(distance)) bias = ShooterConfig.getVelocity(distance) - nominalVelocity;
    }

    // "Back End"

    /**
     * Runs the back intake during a shot. The front one stays off, except in shootWhileCollecting().
     * Spin-up: moves the balls into place while the wheel speeds up, so it rarely costs extra time.
     * Feeding: runs until the balls are gone.
     */
    private void updateShot() {
        if (!shooting) return;
        if (!shooter.isFiring()) {
            shooting = false;
            collecting = false;
            intake.setIntakeOn(false);
        } else if (collecting) {
            shooter.setFireBias(bias); // The robot moves
            Velocity speed = follower.velocity();
            shooter.setFeedAllowed(Math.hypot(speed.vx, speed.vy) < ShooterConfig.MAX_COLLECT_SHOT_SPEED);
            shooter.setBallsSettled(true); // Nothing to wait for, as more balls keep coming
            intake.setIntakeFrontState(true);
            // Until the feeder starts, never push a ball that is already in the slot into the wheel
            intake.setIntakeBackState(shooter.isFeeding() || !intake.isBall1InSlot());
        } else if (shooter.isSpinningUp()) {
            boolean settled = intake.isSettled(ShooterConfig.LOAD_SETTLE_SECONDS)
                    || shotTimer.seconds() > maxSettleTime
                    || loadedBefore && intake.isBall1InSlot();
            shooter.setBallsSettled(settled);
            intake.setIntakeBackState(!settled);
            // The wheel is spinning, so never push a ball that is already in the slot
            boolean slotFree = !intake.isBall1InSlot();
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
        if (flowerIsDown) {
            flowerTimer.reset();
            flowerMoved = true;
        }
        flowerIsDown = false;
        flowerIntake.flowerUp();
    }

    public void flowerDown(){
        flowerIsDown = true;
        flowerIntake.flowerDown();
    }

    /**
     * Spins the wheel up as soon as a ball reaches the first slot, until the balls are gone. Not with the flower
     * intake down: it then starts once that is up, so that no ball is fired by accident while collecting.
     */
    private void updatePreShoot() {
        boolean loaded = intake.hasBall(1);
        if (loaded && !slotLoaded && !shooting) preShootLoaded = true;
        slotLoaded = loaded;
        if (intake.getBallCount() == 0) preShootLoaded = false;
        if (shooting || ended) return;

        if (preShootLoaded && !flowerIsDown) {
            if (!shooter.isPreFiring()) {
                preShoot();
                preShootByBall = true;
            }
        } else if (preShootByBall) {
            preShootByBall = false;
            shooter.turnShooterOff();
        }
    }

    public void update() {
        ran = true;
        if (batteryLog != null) batteryLog.sample(shooter); // Before any new command
        updateBatteryModel();
        follower.update();
        writeBatteryLog();
        updateShot();
        intake.updateIntake();
        updatePreShoot();
        indicators.updateIndicators(canShoot());

        // Keep the last known state while the camera can't tell
        GameState detected = situation.update(follower.pose(), shooter.getState());
        seesHiveState = detected != null;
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

        if(gameState == null || !tracking) {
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

        // While taking in, run the feeder until a ball is in the first slot, and again if it rolls back out
        if (!shooter.isFiring()) {
            boolean backOn = intake.getIntakeBackState();
            boolean backward = intake.getIntakeBackDirection() < 0;
            if (backOn && backward && feederReversed) shooter.setFeederPower(-ShooterConfig.FEEDER_POWER);
            else if (backOn && !backward && !intake.isBall1InSlot()) shooter.setFeederPower(ShooterConfig.LOAD_FEEDER_POWER);
            else shooter.setFeederPower(0);
        }

        BatteryBuffer.setPrediction(batteryModel.predict(getLoads())); // With the new drive powers, before the voltage shows them
        shooter.updateShooter();
        updateLog();
        computeBias();
        if (velocityByDistance && shooter.isPreFiring()) shooter.preFire(nominalVelocity + bias); // The robot moves
    }

    /** Inches from the odometry center to the front, with the flower intake if it is down. */
    public double getFrontLength() {
        boolean out = flowerIsDown || (flowerMoved && flowerTimer.seconds() < flowerUpTime);
        return out ? FRONT + FLOWER_REACH : FRONT;
    }

    /** Whether the last drive() was changed to stay off the hive. */
    public boolean isSlowedByHive() {
        return slowedByHive;
    }

    /**
     * Drives by hand, with powers from -1 to 1 (forward, left and counterclockwise are positive), without touching
     * hiveLines. Only motion toward a line is slowed down, more the closer it is. Everything else is left as it is, so
     * the robot can slide along a line. When it turns next to one, it moves away as far as it needs to.
     */
    public void drive(double forward, double strafe, double turn) {
        double sum = Math.abs(forward) + Math.abs(strafe) + Math.abs(turn);
        if (sum > 1) { // The drivetrain does the same, but the real speeds are needed here
            forward /= sum;
            strafe /= sum;
            turn /= sum;
        }
        double[] wanted = {forward * maxForward, strafe * maxStrafe, turn * maxTurn};
        double[] allowed = limitSpeed(wanted, getHiveLimits(wanted));
        slowedByHive = allowed != wanted;
        if (slowedByHive) follower.manual(allowed[0] / maxForward, allowed[1] / maxStrafe, allowed[2] / maxTurn);
        else follower.manual(forward, strafe, turn);
    }

    /**
     * Limits {a, b, c, max, maxTurning} for the robot's speeds: a * forward + b * left + c * turn may be at most max.
     * c * turn may also be at most maxTurning, which counts how fast the robot really moves away already.
     */
    private List<double[]> getHiveLimits(double[] wanted) {
        List<double[]> limits = new ArrayList<>();
        Pose pose = follower.pose();
        Velocity speed = follower.velocity();
        // Where the robot will be when the command has an effect
        double heading = pose.heading() + speed.omega * driveDelay;
        double x = pose.x() + speed.vx * driveDelay, y = pose.y() + speed.vy * driveDelay;
        double cos = Math.cos(heading), sin = Math.sin(heading);
        double[] moving = {speed.vx * cos + speed.vy * sin, speed.vy * cos - speed.vx * sin, speed.omega};
        if (!Double.isFinite(x + y + heading)) return limits;

        double front = getFrontLength();
        for (double[] line : hiveLines) {
            // Both ends of the line as seen from the robot, forward and left
            double[][] ends = new double[2][];
            for (int i = 0; i < 2; i++) {
                double dx = line[0] - x, dy = line[i + 1] - y;
                ends[i] = new double[]{dx * cos + dy * sin, dy * cos - dx * sin};
            }
            double[] overlap = getOverlap(ends, front);
            if (overlap != null) {
                double[] body = getOverlap(ends, FRONT);
                // Never holds the robot in place because of a wrong position
                if (body == null || body[0] < lostOverlap) addLimit(limits, 0, overlap[1], overlap[2], overlap[3], overlap[4], moving, wanted);
                continue;
            }
            // The closest points of two shapes always include a corner of one of them
            for (double[] end : ends) {
                double px = Math.max(-BACK, Math.min(front, end[0])), py = Math.max(-SIDE, Math.min(SIDE, end[1]));
                addGap(limits, px, py, end[0], end[1], cornerMargin, moving, wanted);
            }
            double lx = ends[1][0] - ends[0][0], ly = ends[1][1] - ends[0][1];
            for (double px : new double[]{-BACK, front}) {
                for (double py : new double[]{-SIDE, SIDE}) {
                    double part = ((px - ends[0][0]) * lx + (py - ends[0][1]) * ly) / (lx * lx + ly * ly);
                    part = Math.max(0, Math.min(1, part));
                    addGap(limits, px, py, ends[0][0] + part * lx, ends[0][1] + part * ly, 0, moving, wanted);
                }
            }
        }
        return limits;
    }

    private static void addGap(List<double[]> limits, double px, double py, double wallX, double wallY, double extraMargin, double[] moving, double[] wanted) {
        double gap = Math.hypot(wallX - px, wallY - py);
        if (gap > 1e-6) addLimit(limits, gap - extraMargin, (wallX - px) / gap, (wallY - py) / gap, px, py, moving, wanted);
    }

    /** Limits how fast the point (px, py) of the robot moves in the direction (nx, ny), where a line is this far away. */
    private static void addLimit(List<double[]> limits, double gap, double nx, double ny, double px, double py, double[] moving, double[] wanted) {
        double left = gap - lineMargin, perTurn = ny * px - nx * py;
        double allowed = Math.min(slowDown * left, Math.sqrt(2 * maxBraking * Math.max(0, left)));
        // Holds the margin while the driver pushes toward the line, but never moves the robot by itself
        if (allowed < 0 && nx * wanted[0] + ny * wanted[1] + perTurn * wanted[2] <= 0) allowed = 0;
        double tooFast = nx * moving[0] + ny * moving[1] + perTurn * moving[2] - allowed;
        if (tooFast > 2) allowed -= brakeGain * (tooFast - 2); // Brakes actively. Slower is only noise.
        if (allowed > maxForward + Math.abs(perTurn) * maxTurn) return; // Too far away to matter
        double turning = Math.max(0, allowed - nx * moving[0] - ny * moving[1]);
        limits.add(new double[]{nx, ny, perTurn, allowed, turning});
    }

    /** @return How far a line reaches into the robot, the shortest direction toward it (x, y) and where (x, y), or null */
    private static double[] getOverlap(double[][] ends, double front) {
        double lx = ends[1][0] - ends[0][0], ly = ends[1][1] - ends[0][1], length = Math.hypot(lx, ly);
        double[][] directions = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {ly / length, -lx / length}, {-ly / length, lx / length}};
        double[] best = null;
        for (double[] n : directions) {
            double robotEdge = Math.max(-BACK * n[0], front * n[0]) + SIDE * Math.abs(n[1]);
            double lineEdge = Math.min(ends[0][0] * n[0] + ends[0][1] * n[1], ends[1][0] * n[0] + ends[1][1] * n[1]);
            double depth = robotEdge - lineEdge;
            if (depth <= 0) return null;
            if (best == null || depth < best[0]) best = new double[]{depth, n[0], n[1], 0, 0};
        }
        // The middle of the part that is inside the robot
        double middleX = 0, middleY = 0;
        int count = 0;
        for (int i = 0; i <= 40; i++) {
            double px = ends[0][0] + lx * i / 40, py = ends[0][1] + ly * i / 40;
            if (px < -BACK || px > front || Math.abs(py) > SIDE) continue;
            middleX += px;
            middleY += py;
            count++;
        }
        if (count > 0) {
            best[3] = middleX / count;
            best[4] = middleY / count;
        }
        return best;
    }

    /** @return The speeds closest to the wanted ones within the limits */
    private static double[] limitSpeed(double[] wanted, List<double[]> limits) {
        double turn = wanted[2];
        for (double[] limit : limits) {
            // Moving away takes longer than turning, so the turn only gets as fast as there is room for
            if (limit[2] * turn > limit[4]) turn = limit[4] / limit[2];
        }
        if (turn == wanted[2] && isAllowed(wanted, limits)) return wanted;

        double[] best = limitMove(wanted, wanted[2], limits); // Makes room for the whole turn
        if (best == null) {
            // Turns slower if the robot can't move away fast enough
            double low = 0, high = 1;
            best = limitMove(wanted, 0, limits);
            for (int i = 0; best != null && i < 5; i++) {
                double middle = (low + high) / 2;
                double[] move = limitMove(wanted, wanted[2] * middle, limits);
                if (move == null) {
                    high = middle;
                } else {
                    low = middle;
                    best = move;
                }
            }
        }
        if (best == null) return new double[3];
        if (Math.abs(turn) < Math.abs(best[2])) best[2] = turn;
        return best;
    }

    /** @return The speeds with this turn that are closest to the wanted ones, or null if none are within the limits */
    private static double[] limitMove(double[] wanted, double turn, List<double[]> limits) {
        double[] best = null;
        double bestChange = Double.POSITIVE_INFINITY;
        // The closest one is the wanted one, or on one limit, or where two limits meet
        for (int i = -1; i < limits.size(); i++) {
            double[] a = i < 0 ? null : limits.get(i);
            double maxA = a == null ? 0 : a[3] - a[2] * turn;
            for (int j = -1; j < i || j < 0; j++) {
                double[] option = {wanted[0], wanted[1], turn};
                if (a != null && j < 0) {
                    double over = a[0] * wanted[0] + a[1] * wanted[1] - maxA;
                    option[0] -= over * a[0];
                    option[1] -= over * a[1];
                } else if (a != null) {
                    double[] b = limits.get(j);
                    double maxB = b[3] - b[2] * turn, cross = a[0] * b[1] - a[1] * b[0];
                    if (Math.abs(cross) < 1e-6) continue;
                    option[0] = (maxA * b[1] - maxB * a[1]) / cross;
                    option[1] = (a[0] * maxB - b[0] * maxA) / cross;
                }
                double change = Math.hypot(option[0] - wanted[0], option[1] - wanted[1]);
                if (change < bestChange && isPossible(option) && isAllowed(option, limits)) {
                    best = option;
                    bestChange = change;
                }
            }
        }
        return best;
    }

    /** Whether the motors are strong enough for these speeds together. */
    private static boolean isPossible(double[] speed) {
        return Math.abs(speed[0]) / maxForward + Math.abs(speed[1]) / maxStrafe + Math.abs(speed[2]) / maxTurn <= 1.001;
    }

    private static boolean isAllowed(double[] speed, List<double[]> limits) {
        for (double[] limit : limits) {
            if (limit[0] * speed[0] + limit[1] * speed[1] + limit[2] * speed[2] > limit[3] + 1e-6) return false;
        }
        return true;
    }

    /**
     * Ends the run: stops shooting, turns the turret to 180 degrees (the back of the robot), and in an auto saves the
     * robot position in FIRST/data/AutoEndPose.csv. Call it once the last shot is done, at least 1 s before the end,
     * and again in the OpMode's stop(). The SDK blocks all motors and servos from there on, so the turret only turns
     * after the first call, while update() still runs. The second call saves the final position.
     */
    public void end() {
        if (isAuto && ran) savePose();
        ended = true;
        setTracking(false);
        stop();
    }

    /** Replaces the last saved position. Inches from the south west corner and degrees, as in the autos. */
    private void savePose() {
        Pose pose = follower.pose();
        if (!Double.isFinite(pose.x()) || !Double.isFinite(pose.y()) || !Double.isFinite(pose.heading())) return;
        File file = getPoseFile();
        file.getParentFile().mkdirs();
        try (FileWriter writer = new FileWriter(file)) {
            writer.write(String.format(Locale.US, "x,y,heading\n%.2f,%.2f,%.2f\n", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        } catch (IOException e) {
            RobotLog.ee("Robot", e, "Could not save the position");
        }
    }

    /** Where the last auto ended, for the start of TeleOp. Null if there is none, or if it ended longer ago than this. */
    public static Pose loadAutoEndPose(double maxAgeSeconds) {
        File file = getPoseFile();
        double age = (System.currentTimeMillis() - file.lastModified()) / 1000.0;
        if (!file.exists() || age > maxAgeSeconds) return null;
        try (Scanner scanner = new Scanner(file)) {
            scanner.nextLine(); // Column names
            String[] values = scanner.nextLine().split(",");
            return new Pose(Double.parseDouble(values[0]), Double.parseDouble(values[1]), Math.toRadians(Double.parseDouble(values[2])));
        } catch (IOException | RuntimeException e) { // Also an incomplete file
            RobotLog.ee("Robot", e, "Could not read the position");
            return null;
        }
    }

    private static File getPoseFile() {
        return new File(Environment.getExternalStorageDirectory(), "FIRST/data/AutoEndPose.csv");
    }
}
