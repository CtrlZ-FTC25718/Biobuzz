package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.logging.MatchLog;
import org.firstinspires.ftc.teamcode.shooter.ClipGuard;
import org.firstinspires.ftc.teamcode.shooter.Shooter;
import org.firstinspires.ftc.teamcode.shooter.TurretZero;
import org.firstinspires.ftc.teamcode.vision.AimBias;
import org.firstinspires.ftc.teamcode.vision.GameStatus;
import org.firstinspires.ftc.teamcode.vision.TagDirection;

import java.util.Locale;

/**
 * Points the turret at the hive, also when the odometry or the turret angle is wrong:
 * <ul><li>{@link AimBias} measures how far the tags are from where they should be, and the turret turns by that much more. The lights
 * flash blue for a small correction and red for a large one.</li>
 * <li>While the position of the robot is unknown, it points at the tags that the camera sees, so that it can measure the position.</li>
 * <li>{@link ClipGuard} stops the turret at the limit switch.</li></ul>
 */
class TurretAim {
    private static final double FLASH_PAUSE_SECONDS = 10; // Between two flashes in the same color

    private final Follower follower;
    private final Shooter shooter;
    private final GameStatus gameStatus;
    private final Alarm alarm;
    private final MatchLog matchLog;
    private final double hiveX;

    private final ClipGuard clipGuard;
    private final AimBias bias;
    private final TagDirection tagDirection = new TagDirection(); // For aimAtTags()

    private final ElapsedTime flashTimer = new ElapsedTime(); // Time since the last flash
    private boolean wasLarge = false, wasSmall = false; // The bias, when it last changed

    TurretAim(Follower follower, Shooter shooter, TurretZero turretZero, GameStatus gameStatus, Alarm alarm, MatchLog matchLog, boolean isRed) {
        this.follower = follower;
        this.shooter = shooter;
        this.gameStatus = gameStatus;
        this.alarm = alarm;
        this.matchLog = matchLog;
        hiveX = Field.getHiveX(isRed);
        clipGuard = new ClipGuard(shooter, turretZero);
        bias = new AimBias(isRed);
    }

    // ---- Once per loop, one of these four

    /** While {@link TurretZero} turns the turret. */
    void release() {
        clipGuard.release();
        watchTags();
    }

    /** Turns the turret to the back of the robot. */
    void hold() {
        checkClip();
        holdAt(Math.PI);
    }

    /** For while the position of the robot is not known: points at the tags that the camera sees, or else to the back. */
    void aimAtTags() {
        checkClip();
        watchTags();
        holdAt(tagDirection.isKnown() ? tagDirection.get() - follower.pose().heading() : Math.PI);
    }

    private void watchTags() {
        tagDirection.update(gameStatus, follower.pose().heading() + shooter.getState());
    }

    /** @param angle From the front of the robot, in radians */
    private void holdAt(double angle) {
        shooter.setMode("Hold");
        shooter.setHold(Math.toDegrees(Field.wrap(angle - Math.PI)) + 180); // 0 to 360
        shooter.track();
    }

    /**
     * Turns the turret to the hive.
     * @param targetY Where it aims
     * @param speed Of the robot, in in/s
     */
    void track(double targetY, double speed) {
        checkClip();
        if (bias.update(gameStatus.getTags(), gameStatus.getFrameTime(), follower.pose(), shooter.getState(), speed)) report();
        shooter.setMode("Track");
        shooter.setTarget(new double[]{hiveX, targetY});
        shooter.setAimBias(bias.get());
        shooter.track();
    }

    // ---- Corrections

    /** Flashes and logs, but not for every step of a bias that keeps growing. */
    private void report() {
        boolean isNew = bias.isLarge() && !wasLarge || bias.isSmall() && !wasSmall || flashTimer.seconds() > FLASH_PAUSE_SECONDS;
        wasLarge = bias.isLarge();
        wasSmall = bias.isSmall();
        if (!isNew || !wasLarge && !wasSmall) return;
        flash(wasLarge);
        matchLog.recordEvent(String.format(Locale.US, "aim corrected by %.1f deg", getBias()));
    }

    private void flash(boolean large) {
        flashTimer.reset();
        alarm.flash(large);
    }

    /** For when the camera has found the position. The turret now aims, which is a large correction if it was unknown before. */
    void usePosition(boolean wasUnknown) {
        resetBias();
        if (wasUnknown) flash(true);
    }

    /** The bias made up for the wrong turret angle too, so it has to change with it. */
    private void checkClip() {
        if (!clipGuard.update()) return;
        bias.set(bias.get() + Math.toRadians(clipGuard.getCorrection()));
        alarm.start();
        matchLog.recordEvent(clipGuard.getStatus());
    }

    /** For when the position or the turret angle was corrected in another way. */
    void resetBias() {
        bias.reset();
    }

    // ---- Questions

    /** The turret angle as if the odometry were right, in radians. */
    double getCorrectedAngle() {
        return shooter.getState() - bias.get();
    }

    /** By how many degrees the camera corrects the aim. Positive is counterclockwise. */
    double getBias() {
        return Math.toDegrees(bias.get());
    }

    /** For telemetry: how the camera corrects the aim. */
    String getStatus() {
        return String.format(Locale.US, "%s%.1f deg", bias.isLarge() ? "LARGE, " : "", getBias());
    }

    /** For telemetry: what the limit switch found wrong with the turret angle, or empty. */
    String getClipStatus() {
        return clipGuard.getStatus();
    }
}
