package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.battery.BatteryMonitor;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.GameState;
import org.firstinspires.ftc.teamcode.field.HiveGuard;
import org.firstinspires.ftc.teamcode.logging.MatchLog;
import org.firstinspires.ftc.teamcode.pedro.BufferedMecanum;
import org.firstinspires.ftc.teamcode.shooter.Shooter;
import org.firstinspires.ftc.teamcode.shooter.ShooterConfig;
import org.firstinspires.ftc.teamcode.shooter.TurretZero;
import org.firstinspires.ftc.teamcode.vision.GameStatus;

import java.util.Locale;

/**
 * The whole robot. OpModes tell it what to do (shoot(), intake(), drive() and so on) and call update() once per loop, which
 * does it. At the end of a run they call end() and then close().
 */
public class Robot {
    /** The kind of shot that is running: started by shoot(), shootLoaded() or shootWhileCollecting(). */
    private enum Shot { NONE, NORMAL, LOADED, COLLECTING }

    /** Size of the robot, in inches from its odometry center. SIDE counts for both sides. */
    public static final double FRONT = 10, BACK = 8, SIDE = 8.625;
    static final double FLOWER_REACH = 7.25; // How far the flower intake sticks out past the front when down, about
    private static final double FLOWER_MOVE_SECONDS = 0.5; // Until it is really up or down

    // The field, in inches. The turret aims at the middle of the opening of the raised cell, and the velocity is for its distance
    private static final double SOUTH_TARGET_Y = 56, NORTH_TARGET_Y = 88;
    private static final double TILE = 24;

    private static final double MAX_SETTLE_SECONDS = 1.5; // A flickering sensor must not hold up a shot for longer
    private static final double COLLECT_SHOT_SECONDS = 30; // Longer than it is ever used, as stop() ends it
    private static final double GONE_SECONDS = 0.2; // The last ball leaves the wheel within 0.1 s of the sensors
    private static final double EMPTY_SECONDS = 0.5; // Longer than the time from one feeder pulse to the next
    private static final double HAS_BALLS_SECONDS = 0.2; // Longer than a flicker of a sensor
    private static final double SHOOT_ANGLE = 25; // Degrees the turret may be from the back of the robot for purple lights

    /** Drives the robot and knows where it is. */
    public final Follower follower;
    /** The intake motors and the ball sensors. */
    public final Intake intake;
    /** The wheel and the feeder, and also the turret. */
    public final Shooter shooter;
    /** The arm that takes balls out of a flower. */
    public final FlowerIntake flowerIntake;
    /** The lights. */
    public final RGBIndicators indicators;
    /** Blinks the lights and rumbles the gamepads. The OpMode must call its update(). */
    public final Alarm alarm;
    /** The camera, and which side of the hive is up. */
    public final GameStatus gameStatus;
    private final TurretZero turretZero;
    private final TurretAim aim;
    private final PositionFinder position;
    private final HiveGuard hiveGuard;
    private boolean hiveGuardOn = true; // For drive(). The paths of autos are always guarded
    private final boolean isRed;
    private final boolean isAuto;

    // Aiming
    private GameState gameState; // The last known one
    private boolean seesHiveState = false; // Whether the camera could tell the state in the last loop
    private boolean tracking = true;
    private boolean lastAutoWasOther = false; // Whether the last auto was for the other alliance
    private final double nominalVelocity = ShooterConfig.TARGET_VELOCITY; // Shooter also only reads it once
    private double bias = 0; // Added to nominalVelocity

    // The shot that is running
    private Shot shot = Shot.NONE;
    private int loadedBalls = 0; // The most that the sensors saw in this shot before it fed
    private boolean ballsSeen = false; // Whether the sensors saw a ball while feeding
    private final ElapsedTime shotTimer = new ElapsedTime(); // Time since shoot()
    private final ElapsedTime emptyTimer = new ElapsedTime(); // Time since a ball was last seen while feeding

    // After a volley in an auto: runs everything backward, in case a ball is left before the wheel
    private boolean clearing = false;
    private boolean ballReturned = false; // Whether a sensor saw a ball in the last loop
    private final ElapsedTime clearTimer = new ElapsedTime(); // Time since it started

    // Spinning the wheel up early
    private boolean slot1Loaded = false; // In the last loop
    private boolean ballsWaiting = false; // Whether loaded balls want the wheel ready
    private boolean startedByBall = false; // Whether a ball started the wheel, not preShoot()

    private boolean feederReversed = false; // Whether the feeder also runs backward while the back intake does
    private boolean flowerIsDown = false;
    private boolean flowerWasDown = false;
    private final ElapsedTime flowerTimer = new ElapsedTime(); // Time since the flower intake started to move

    private boolean ended = false;

    private final MatchLog matchLog;
    private final BatteryMonitor battery;

    /**
     * @param color "Red" or "Blue"
     * @param turretStartAngle Where the turret points at init, in degrees from the front
     * @param ballCount Balls in the robot at the start, only for the log
     */
    public Robot(HardwareMap hardwareMap, Telemetry telemetry, Follower follower, String color, double turretStartAngle, int ballCount, boolean isAuto) {
        this.follower = follower;
        this.isRed = color.equals("Red");
        this.isAuto = isAuto;
        this.matchLog = new MatchLog(this, ballCount);

        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap, telemetry, follower, turretStartAngle, ShooterConfig.TARGET_VELOCITY, isAuto);
        turretZero = new TurretZero(hardwareMap, shooter);
        flowerIntake = new FlowerIntake(hardwareMap);
        indicators = new RGBIndicators(hardwareMap, intake);
        alarm = new Alarm(indicators);
        showBalls();
        gameStatus = new GameStatus(hardwareMap, color);
        position = new PositionFinder(follower, shooter, gameStatus, alarm, matchLog);
        aim = new TurretAim(follower, shooter, turretZero, gameStatus, alarm, matchLog, isRed);
        hiveGuard = new HiveGuard(follower);
        if (isAuto) ((BufferedMecanum) follower.drivetrain).setGuard(powers -> hiveGuard.limit(powers, getFrontLength()));

        battery = new BatteryMonitor(hardwareMap, this, isAuto ? "INIT" : "TELEOP");
        matchLog.recordEvent("init; " + color + "; " + gameStatus.getSetup());
    }

    // ==== Once per loop. The order of these steps matters

    /** Reads all sensors, and then moves everything. Call it exactly once per loop. */
    public void update() {
        // Read everything before any new command
        battery.read();
        turretZero.watchSwitch();
        follower.update();
        turretZero.watchSwitch();
        battery.writeLog();
        if (isAuto) LastAuto.save(follower.pose(), isRed, gameState);
        else LastAuto.clear(); // Wrong from now on, as the robot drives

        // Balls
        updateShot();
        updateClearing();
        intake.setBackingUp(shooter.isBackingUp());
        intake.setClearing(clearing);
        intake.setRejectsWhenFull(isAuto && !isShooting()); // TeleOp does this itself
        intake.update();
        updatePreShoot();
        turretZero.watchSwitch();
        if (!alarm.updateLights()) indicators.update(canShoot());

        // Aim
        updateGameState();
        matchLog.updateBallCount();
        aimTurret();
        turretZero.watchSwitch();

        // Feeder and wheel
        updateFeeder();
        battery.predict(); // With the new drive powers
        shooter.setBallsSeen(shot == Shot.COLLECTING || intake.getBallCount() > 0); // While collecting, more may come any time
        shooter.updateShooter();

        matchLog.update();
        turretZero.watchSwitch();
        updateBias();
        if (shooter.isPreFiring()) shooter.preFire(nominalVelocity + bias); // The robot moves
    }

    /**
     * Runs the intake during a shot. Shooter decides when the next phase starts, and runs the wheel and the feeder pulses.
     * The front intake stays off, except in shootWhileCollecting().
     */
    private void updateShot() {
        if (shot == Shot.NONE) return;
        shooter.setFireBias(bias); // The robot may move
        Shooter.Phase phase = shooter.getPhase();
        if (phase == Shooter.Phase.SPIN_UP || phase == Shooter.Phase.WAIT) countLoadedBalls();
        if (phase == Shooter.Phase.NONE) finishShot();
        else if (shot == Shot.COLLECTING) updateCollectingShot();
        else if (phase == Shooter.Phase.SPIN_UP) loadBalls();
        else if (phase == Shooter.Phase.WAIT) waitForFeeder();
        else feedBalls();
    }

    /** So that the shot goes on if a feeder pulse releases no ball. While collecting, it goes on anyway. */
    private void countLoadedBalls() {
        if (shot == Shot.COLLECTING) return;
        loadedBalls = Math.max(loadedBalls, intake.getBallCount());
        shooter.expectBalls(loadedBalls);
    }

    /** While the wheel speeds up: moves the balls into place. */
    private void loadBalls() {
        boolean settled = intake.isSettled(ShooterConfig.LOAD_SETTLE_SECONDS)
                || shotTimer.seconds() > MAX_SETTLE_SECONDS
                || shot == Shot.LOADED && intake.readSlot1();
        shooter.setBallsSettled(settled);
        intake.setBackOn(!settled);
        // The wheel is spinning, so never push a ball that is already in the slot
        boolean slotFree = !intake.readSlot1();
        shooter.setFeederPower(!settled && slotFree ? ShooterConfig.LOAD_FEEDER_POWER : 0);
    }

    /** The wheel is ready, and the feeder starts after PRE_FEED_SECONDS. */
    private void waitForFeeder() {
        intake.setBackOn(false);
        shooter.setFeederPower(0);
    }

    /** Runs the back intake until the balls are gone. One can be stuck in the feeder, where the sensors do not see it. */
    private void feedBalls() {
        if (intake.getBallCount() > 0) {
            ballsSeen = true;
            emptyTimer.reset();
        }
        boolean empty = ballsSeen && emptyTimer.seconds() > EMPTY_SECONDS && !shooter.isMissingBalls();
        intake.setBackOn(!empty);
    }

    private void finishShot() {
        if (shot != Shot.COLLECTING) {
            matchLog.recordEvent(String.format(Locale.US, "fired %d of %d; %d extra pulses; %d back-ups%s", shooter.getFiredBalls(), loadedBalls,
                    shooter.getExtraPulses(), shooter.getBackUps(), shooter.isBallInDeadZone() ? "; last ball stuck" : ""));
        }
        shot = Shot.NONE;
        intake.setOn(false);
        startClearing();
    }

    /** Not with balls in the sensors, as the front intake would push them out. */
    private void startClearing() {
        if (!isAuto || ended || ShooterConfig.CLEAR_SECONDS <= 0 || hasBalls()) return;
        clearing = true;
        ballReturned = false;
        clearTimer.reset();
    }

    /** Ends once two readings in a row show a ball, as one can be a flicker. */
    private void updateClearing() {
        if (!clearing) return;
        boolean seen = intake.getBallCount() > 0;
        boolean found = seen && ballReturned;
        ballReturned = seen;
        if (found) matchLog.recordEvent("ball came back after the volley");
        if (found || clearTimer.seconds() > ShooterConfig.CLEAR_SECONDS) clearing = false;
    }

    private void updateCollectingShot() {
        shooter.setFeedAllowed(getSpeed() < ShooterConfig.MAX_COLLECT_SHOT_SPEED);
        shooter.setBallsSettled(true); // Nothing to wait for, as more balls keep coming
        intake.setFrontOn(true);
        // Until the feeder starts, never push a ball that is already in the slot into the wheel
        intake.setBackOn(shooter.isFeeding() || !intake.readSlot1());
    }

    /**
     * Spins the wheel up as soon as a ball reaches the first slot, until the balls are gone. Not with the flower intake
     * down: it then starts once that is up, so that no ball is fired by accident while collecting.
     */
    private void updatePreShoot() {
        boolean loaded = intake.hasBall(1);
        if (loaded && !slot1Loaded && !isShooting()) ballsWaiting = true;
        if (intake.getBallCount() == 0) ballsWaiting = false;
        slot1Loaded = loaded;
        if (isShooting() || ended) return;

        boolean wanted = ballsWaiting && !flowerIsDown;
        if (wanted && !shooter.isPreFiring()) {
            preShoot();
            startedByBall = true;
        } else if (!wanted && startedByBall) {
            startedByBall = false;
            shooter.turnShooterOff();
        }
    }

    /** Keeps the last known state while the camera can't tell. */
    private void updateGameState() {
        boolean wasUnknown = isPositionUnknown();
        if (wasUnknown) {
            gameStatus.readCamera();
        } else {
            GameState detected = gameStatus.update(follower.pose(), aim.getCorrectedAngle());
            seesHiveState = detected != null;
            if (detected != null) gameState = detected;
        }
        if (turretZero.isTurning() || !position.update()) return;
        aim.usePosition(wasUnknown);
        GameState state = position.getState(isRed);
        if (wasUnknown && state != null) gameState = state;
    }

    private void aimTurret() {
        if (turretZero.update(!isPositionUnknown(), position.isMeasuring())) {
            aim.release();
            if (turretZero.isTurningBack()) finishZeroing();
        } else if (!tracking || isZeroing()) {
            aim.hold();
        } else if (isPositionUnknown()) {
            aim.aimAtTags();
        } else if (gameState == null) {
            aim.hold();
        } else {
            aim.track(getTargetY(), getSpeed());
        }
    }

    /** While taking in, runs the feeder until a ball is in the first slot, and again if it rolls back out. Not during a shot. */
    private void updateFeeder() {
        if (shooter.isFiring()) return;
        double power = 0;
        if (clearing) {
            power = -ShooterConfig.FEEDER_POWER;
        } else if (intake.isBackOn()) {
            boolean backward = intake.getBackDirection() < 0;
            if (backward && feederReversed) power = -ShooterConfig.FEEDER_POWER;
            else if (!backward && !intake.readSlot1()) power = ShooterConfig.LOAD_FEEDER_POWER;
        }
        shooter.setFeederPower(power);
    }

    /** Sets the wheel velocity by the distance to the target and the turret angle, see {@link ShooterConfig#getVelocity}. */
    private void updateBias() {
        bias = 0.0;
        if (gameState == null || isPositionUnknown()) return; // The distance is not known yet
        Pose pose = follower.pose();
        double distance = Math.hypot(Field.getHiveX(isRed) - pose.x(), getTargetY() - pose.y());
        if (Double.isFinite(distance)) bias = ShooterConfig.getVelocity(distance, shooter.getState()) - nominalVelocity;
    }

    private double getTargetY() {
        return isSouthUp() ? SOUTH_TARGET_Y : NORTH_TARGET_Y;
    }

    private boolean isSouthUp() {
        return gameState == GameState.RED_SOUTH || gameState == GameState.BLUE_SOUTH;
    }

    // ==== Shooting

    /** Shoots the balls that are loaded, in {@link ShooterConfig}.FEED_SECONDS. */
    public void shoot() {
        intake.setOn(false); // update() runs the back one when needed
        clearing = false;
        shotTimer.reset();
        shot = Shot.NORMAL;
        loadedBalls = 0;
        ballsSeen = false;
        ballsWaiting = false;
        startedByBall = false;
        updateBias();
        shooter.startFire(bias, ShooterConfig.FEED_SECONDS);
        matchLog.recordEvent(String.format(Locale.US, "shoot at %.0f", nominalVelocity + bias));
    }

    /** Like shoot(), but does not wait for the balls to settle if one is in the first slot. For after a drive with the intake on. */
    public void shootLoaded() {
        shoot();
        shot = Shot.LOADED;
    }

    /** Takes balls in and shoots each one right away, until stop(). Call preShoot() well before, so that the first is not late. */
    public void shootWhileCollecting() {
        shoot();
        shot = Shot.COLLECTING;
        intake.setDirection(1);
        shooter.startQuickFire(bias, COLLECT_SHOT_SECONDS);
    }

    /** Turns off the intake and the flywheel. Does not affect driving or the turret. */
    public void stop() {
        if (isShooting()) startClearing();
        shot = Shot.NONE;
        ballsWaiting = false;
        startedByBall = false;
        intake.setOn(false);
        shooter.stopFire();
    }

    /** True from shoot() until the shot has ended. */
    public boolean isShooting() {
        return shot != Shot.NONE;
    }

    /** Whether the balls of this shot are gone. It goes on for a moment, in case the sensors missed one. */
    public boolean isShotEmpty() {
        return (shot == Shot.NORMAL || shot == Shot.LOADED) && ballsSeen && emptyTimer.seconds() > GONE_SECONDS
                && !shooter.isMissingBalls();
    }

    /** Spins the wheel up until shoot() or stopPreShoot(), with or without balls. A ball in the first slot also does this. */
    public void preShoot() {
        shooter.preFire(nominalVelocity + bias);
        startedByBall = false;
    }

    /** Turns the wheel off until preShoot() or the next ball that reaches the first slot. */
    public void stopPreShoot() {
        ballsWaiting = false;
        startedByBall = false;
        shooter.turnShooterOff();
    }

    /** Whether the wheel runs without a shot, see {@link #preShoot()}. */
    public boolean isPreShooting() {
        return shooter.isPreFiring();
    }

    /** Raises the wheel velocity by {@link ShooterConfig}.BOOST_VELOCITY, also during a shot. Does not start the wheel. */
    public void setBoost(boolean boost) {
        shooter.setBoost(boost ? ShooterConfig.BOOST_VELOCITY : 0);
    }

    // ==== Intake. Nothing here works during a shot, which needs the back intake, except rejectFrontIntake()

    /** Takes balls in. Also ends any rejecting or reversing. */
    public void intake() {
        if (isShooting()) return;
        intake.setDirection(1);
        intake.setOn(true); // update() runs the feeder
    }

    /** Keeps the balls it has and pushes others out: the back intake stops and the front one runs backward. */
    public void rejectBalls() {
        if (isShooting()) return;
        intake.setBackOn(false);
        rejectFrontIntake();
    }

    /** Runs only the front intake backward, to push balls out. Set its direction back to 1 afterwards. */
    public void rejectFrontIntake() {
        intake.setFrontDirection(-1);
        intake.setFrontOn(true);
    }

    /** Runs both intakes backward. Set the directions back to 1 afterwards. */
    public void reverseIntake() {
        if (isShooting()) return;
        intake.setDirection(-1);
        intake.setOn(true);
        feederReversed = false;
    }

    /** Runs both intakes and the feeder backward. Set the directions back to 1 afterwards. */
    public void reverseIntakeAndFeeder() {
        if (isShooting()) return;
        reverseIntake();
        feederReversed = true; // update() runs the feeder
    }

    /** Whether the front intake is told to run. It stops by itself when full. */
    public boolean isIntakeOn() {
        return intake.isFrontOn() && !intake.isFull();
    }

    /** Whether all four slots have a ball. */
    public boolean isFull() {
        return intake.isFull();
    }

    /** Whether there are balls in it, for longer than a sensor flickers. */
    public boolean hasBalls() {
        return intake.hasBallsFor(HAS_BALLS_SECONDS);
    }

    /** How many balls the sensors see right now. */
    public int getSeenBalls() {
        return intake.getBallCount();
    }

    /** Reads the ball sensors and sets the lights, without moving anything. For init, as update() does it afterwards. */
    public void showBalls() {
        intake.updateBallCount();
        indicators.update(false);
    }

    /** Moves the balls without update() and without the wheel, for init. @param direction 1 for in, -1 for out, 0 to stop */
    public void wiggleIntake(int direction) {
        intake.setDirection(direction < 0 ? -1 : 1);
        intake.setOn(direction != 0);
        intake.update();
        updateFeeder();
    }

    /** Raises the flower intake. */
    public void flowerUp() {
        if (flowerIsDown) {
            flowerTimer.reset();
            flowerWasDown = true;
        }
        flowerIsDown = false;
        flowerIntake.flowerUp();
    }

    /** Lowers the flower intake. It takes a moment, see {@link #isFlowerReady()}. */
    public void flowerDown() {
        if (flowerIsDown) return;
        flowerIsDown = true;
        flowerTimer.reset();
        flowerIntake.flowerDown();
    }

    /** Whether the flower intake was told to go down. */
    public boolean isFlowerDown() {
        return flowerIsDown;
    }

    /** Whether the flower intake has had the time to get down. */
    public boolean isFlowerReady() {
        return flowerIsDown && flowerTimer.seconds() > FLOWER_MOVE_SECONDS;
    }

    // ==== Driving

    /** Speed of following paths. 1 is normal. */
    public void setPathSpeed(double speed) {
        ((BufferedMecanum) follower.drivetrain).setAutoSpeed(speed);
    }

    /**
     * Drives by hand, with powers from -1 to 1 (forward, left and counterclockwise are positive), without touching the hive unless
     * the protection is off.
     */
    public void drive(double forward, double strafe, double turn) {
        boolean guarded = hiveGuardOn && !isPositionUnknown(); // Without the position it would slow down in the wrong places
        if (!guarded) follower.manual(forward, strafe, turn);
        else hiveGuard.drive(forward, strafe, turn, getFrontLength());
    }

    /** Turns the protection of the hive in {@link #drive} off, or on again. It is on at init. */
    public void toggleHiveGuard() {
        hiveGuardOn = !hiveGuardOn;
    }

    /** Whether {@link #drive} keeps the robot off the hive once its position is known. */
    public boolean isHiveGuardOn() {
        return hiveGuardOn;
    }

    /** How fast the robot moves, in in/s. */
    public double getSpeed() {
        Velocity speed = follower.velocity();
        return Math.hypot(speed.vx, speed.vy);
    }

    /** Whether the robot was just slowed down to stay off the hive. */
    public boolean isSlowedByHive() {
        return hiveGuardOn && !isPositionUnknown() && hiveGuard.isSlowing();
    }

    /** Inches from the odometry center to the front, with the flower intake if it is down. */
    public double getFrontLength() {
        boolean goingUp = flowerWasDown && flowerTimer.seconds() < FLOWER_MOVE_SECONDS;
        return flowerIsDown || goingUp ? FRONT + FLOWER_REACH : FRONT;
    }

    // ==== Finding the position

    /**
     * For the init of TeleOp: starts where the last auto ended, and with the side of the hive that was up then. The first time
     * that the camera sees enough tags while the robot stands still for about 0.7 s, update() replaces the position with
     * what the camera sees. After that, it turns the alarm on if the two do not match any more.
     *
     * <p>Without an auto (see {@link LastAuto}), the position is unknown until the camera sees the tags. Until then the turret
     * looks for them, the wheel uses its normal velocity, and nothing slows the robot down near the hive. The position
     * of the follower means nothing until then.
     */
    public void findPosition() {
        position.start();
        if (!LastAuto.exists()) return;
        lastAutoWasOther = LastAuto.isRed() != isRed;
        if (!lastAutoWasOther && LastAuto.getGameState() != null) gameState = LastAuto.getGameState();
    }

    /** Sets the position by hand, with the robot at a place that is known exactly. The camera then does not replace it. */
    public void setPosition(Pose pose) {
        position.set(pose);
        aim.resetBias();
    }

    /** For telemetry: how far the odometry is from what the camera sees, or empty while they match. */
    public String getPositionError() {
        return position.getError();
    }

    /** Whether the last auto was for the other alliance, so this is probably the wrong TeleOp. Known after findPosition(). */
    public boolean isLastAutoOther() {
        return lastAutoWasOther;
    }

    /** Whether it still looks for its position, see {@link #findPosition()}. */
    public boolean isPositionUnknown() {
        return position.isUnknown();
    }

    /** For telemetry: where the position is from, or what to do to get one. */
    public String getPositionStatus() {
        return isPositionUnknown() && turretZero.isTurning() ? "UNKNOWN, first the turret has to finish" : position.getStatus();
    }

    // ==== Turret and hive

    /**
     * Finds out where the turret really points, see {@link TurretZero}. Call it once, when TeleOp starts. The turret must point about
     * to the back before, and does not aim until it is done.
     */
    public void zeroTurret() {
        turretZero.start();
    }

    private void finishZeroing() {
        aim.resetBias();
        if (turretZero.isZeroed()) position.correctTurret(turretZero.getCorrection());
        matchLog.recordEvent("turret " + turretZero.getStatus());
        if (!turretZero.isZeroed()) alarm.start();
        if (isPositionUnknown() && tracking) turretZero.skipTurningBack(); // Turns to the tags that it saw, if any
    }

    /** Whether the switch at the clip angle is on, which it never is with the turret at the back. */
    public boolean isTurretSwitchOn() {
        return turretZero.isSwitchOn();
    }

    /** What is wrong with the connection of that switch, or empty, see {@link TurretZero#getSwitchProblem()}. */
    public String getTurretSwitchProblem() {
        return turretZero.getSwitchProblem();
    }

    /** Whether that switch was on since the robot was turned on. */
    public boolean isTurretSwitchSeen() {
        return turretZero.isSwitchSeen();
    }

    /** Whether zeroTurret() is still at work, so the turret does not aim. */
    public boolean isZeroing() {
        return turretZero.isRunning();
    }

    /** For telemetry: what zeroTurret() does, or how it ended. */
    public String getZeroStatus() {
        return turretZero.getStatus();
    }

    /** For telemetry: by how much the camera corrects the aim. */
    public String getAimStatus() {
        return aim.getStatus();
    }

    /** For telemetry: what the limit switch found wrong with the turret angle, or empty. */
    public String getClipStatus() {
        return aim.getClipStatus();
    }

    /** False holds the turret at 180 degrees, the back of the robot. */
    public void setTracking(boolean tracking) {
        this.tracking = tracking;
    }

    /** Degrees from the turret to the back of the robot, -180 to 180. */
    public double getTurretOffset() {
        return shooter.getDegreesFromBack();
    }

    /** Whether the turret is near the back of the robot and the robot is in front of the hive. Only a hint for the lights. */
    public boolean canShoot() {
        return !isZeroing() && !isPositionUnknown() && Math.abs(getTurretOffset()) <= SHOOT_ANGLE && isInFrontOfHive();
    }

    /** Whether the center of the robot is in the 2 by 2 tiles north or south of the hive. */
    private boolean isInFrontOfHive() {
        Pose pose = follower.pose();
        return Math.abs(pose.x() - Field.CENTER) <= TILE && Math.abs(pose.y() - Field.HIVE_Y) >= TILE;
    }

    /** The last state seen by the camera or set, or null if there is none yet. */
    public GameState getGameState() {
        return gameState;
    }

    /** Sets the state to assume until the camera sees a tag, so the turret can aim right away. */
    public void setGameState(GameState state) {
        gameState = state;
    }

    /** Whether the camera can tell right now which side is up. If not, getGameState() is from earlier. */
    public boolean seesHiveState() {
        return seesHiveState;
    }

    /** Whether the hive seems to have tipped away from the robot, also while driving. See {@link GameStatus#seesTip}. */
    public boolean seesTip() {
        return gameStatus.seesTip();
    }

    /** A place the robot will check for a tip from without having been there before. */
    public void expectTagsAt(Pose pose) {
        gameStatus.expectTagsAt(pose);
    }

    /** Looks for tags without moving anything. For init, to see before the start whether a tip can be detected. */
    public void checkCamera() {
        if (isPositionUnknown()) gameStatus.readCamera();
        else gameStatus.update(follower.pose(), shooter.getState());
    }

    /** Whether the camera answers. */
    public boolean isCameraConnected() {
        return gameStatus.isConnected();
    }

    /** For telemetry: what the camera sees, or why it sees nothing. */
    public String getVisibleTags() {
        return gameStatus.getSummary();
    }

    // ==== End of the run

    /**
     * Stops shooting and turns the turret to the back of the robot. Call it once the last shot is done, at least 1 s before
     * the end, and again in the OpMode's stop(). The SDK blocks all motors from there on, so the turret only turns after the
     * first call.
     */
    public void end() {
        ended = true;
        clearing = false;
        setTracking(false);
        stop();
    }

    /** Call last, from the OpMode's stop(). */
    public void close() {
        matchLog.close();
        battery.close();
        gameStatus.close();
    }

    /** Names what the OpMode does now, for the run log and the battery log. */
    public void logEvent(String event) {
        battery.setTask(event);
        matchLog.recordEvent(event);
    }
}
