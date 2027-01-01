package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.logging.MatchLog;
import org.firstinspires.ftc.teamcode.shooter.ClipGuard;
import org.firstinspires.ftc.teamcode.shooter.Shooter;
import org.firstinspires.ftc.teamcode.shooter.TagSweep;
import org.firstinspires.ftc.teamcode.shooter.TurretZero;
import org.firstinspires.ftc.teamcode.vision.AimBias;
import org.firstinspires.ftc.teamcode.vision.GameStatus;

import java.util.Locale;

/**
 * Points the turret at the hive, also when the odometry or the turret angle is wrong:
 * <ul><li>{@link AimBias} measures how far the tags are from where they should be, and the turret turns by that much more. The lights
 * flash blue for a small correction and red for a large one.</li>
 * <li>If the camera sees no tags for a while where it should, {@link TagSweep} looks for them.</li>
 * <li>{@link ClipGuard} stops the turret at the limit switch.</li></ul>
 */
class TurretAim {
    private static final double SWEEP_AFTER_SECONDS = 3; // Without tags where there should be some. A tip shows after 0.8 s
    private static final double SWEEP_PAUSE_SECONDS = 10; // From one sweep that found nothing to the next
    private static final double SWEEP_MAX_X = 40, SWEEP_MIN_Y = 30; // Inches from the middle of the hive
    private static final double SWEEP_MAX_SPEED = 12; // in/s
    private static final double AIMED_ANGLE = 10; // Degrees from the target
    private static final double FLASH_PAUSE_SECONDS = 10; // Between two flashes in the same color

    private final Follower follower;
    private final Shooter shooter;
    private final GameStatus gameStatus;
    private final Alarm alarm;
    private final MatchLog matchLog;
    private final double hiveX;

    private final ClipGuard clipGuard;
    private final TagSweep sweep;
    private final AimBias bias;

    private final ElapsedTime noTagsTimer = new ElapsedTime(); // Time without tags where there should be some
    private final ElapsedTime sweepTimer = new ElapsedTime(); // Time since the last sweep ended
    private final ElapsedTime flashTimer = new ElapsedTime(); // Time since the last flash
    private boolean sweepAllowed = true;
    private boolean sweptInVain = false; // Whether the last sweep found nothing, and no tags were seen since
    private boolean comingBack = false; // From a sweep
    private boolean wasLarge = false, wasSmall = false; // The bias, when it last changed

    TurretAim(Follower follower, Shooter shooter, TurretZero turretZero, GameStatus gameStatus, Alarm alarm, MatchLog matchLog, boolean isRed) {
        this.follower = follower;
        this.shooter = shooter;
        this.gameStatus = gameStatus;
        this.alarm = alarm;
        this.matchLog = matchLog;
        hiveX = Field.getHiveX(isRed);
        clipGuard = new ClipGuard(shooter, turretZero);
        sweep = new TagSweep(shooter);
        bias = new AimBias(isRed);
    }

    // ---- Once per loop, one of these three

    /** While {@link TurretZero} turns the turret. */
    void release() {
        clipGuard.release();
    }

    /** Turns the turret to the back of the robot. */
    void hold() {
        checkClip();
        sweep.stop();
        comingBack = false;
        noTagsTimer.reset();
        shooter.setMode("Hold");
        shooter.setHold(180);
        shooter.track();
    }

    /**
     * Turns the turret to the hive.
     * @param targetY Where it aims
     * @param southUp Which side of the hive is up
     * @param shooting Whether a shot is running, so it must not sweep
     */
    void track(double targetY, boolean southUp, double speed, boolean shooting) {
        checkClip();
        if (bias.update(gameStatus.getTags(), gameStatus.getFrameTime(), follower.pose(), shooter.getState(), speed)) report();
        boolean seesTags = Double.isFinite(bias.getMeasured());
        if (seesTags) sweptInVain = false;
        if (seesTags || !shouldSeeTags(speed, shooting)) noTagsTimer.reset();

        if (sweep.isRunning()) updateSweep(seesTags, shooting);
        else if (noTagsTimer.seconds() > SWEEP_AFTER_SECONDS && canSweepAgain(southUp)) startSweep();
        if (sweep.isRunning()) return;

        shooter.setMode("Track");
        shooter.setTarget(new double[]{hiveX, targetY});
        shooter.setAimBias(bias.get());
        shooter.track();
        if (shooter.getErrorDegrees() < AIMED_ANGLE) comingBack = false;
    }

    // ---- Looking for tags

    /** Whether the robot stands where the tags of a raised cell would be in view, and the turret points there. */
    private boolean shouldSeeTags(double speed, boolean shooting) {
        Pose pose = follower.pose();
        boolean inView = Math.abs(pose.x() - hiveX) < SWEEP_MAX_X && Math.abs(pose.y() - Field.HIVE_Y) > SWEEP_MIN_Y;
        return sweepAllowed && !shooting && gameStatus.isConnected() && inView && speed < SWEEP_MAX_SPEED
                && shooter.getErrorDegrees() < AIMED_ANGLE;
    }

    /** After a tip there are no tags on this side, so a second sweep is only worth it if this side should be up. */
    private boolean canSweepAgain(boolean southUp) {
        boolean inSouth = follower.pose().y() < Field.HIVE_Y;
        return !sweptInVain || inSouth == southUp && sweepTimer.seconds() > SWEEP_PAUSE_SECONDS;
    }

    private void startSweep() {
        sweep.start();
        matchLog.recordEvent("sweep for tags");
    }

    private void updateSweep(boolean seesTags, boolean shooting) {
        if (seesTags) {
            bias.set(bias.getMeasured()); // About right, as the turret moves. It is measured again when it has stopped
            report();
            endSweep("found tags");
        } else if (shooting) {
            endSweep("stopped for a shot");
        } else {
            sweep.update();
            if (sweep.isRunning()) return;
            sweptInVain = true;
            endSweep("found nothing");
        }
    }

    private void endSweep(String result) {
        sweep.stop();
        comingBack = true;
        sweepTimer.reset();
        noTagsTimer.reset();
        matchLog.recordEvent("sweep " + result);
    }

    // ---- Corrections

    /** Flashes and logs, but not for every step of a bias that keeps growing. */
    private void report() {
        boolean isNew = bias.isLarge() && !wasLarge || bias.isSmall() && !wasSmall || flashTimer.seconds() > FLASH_PAUSE_SECONDS;
        wasLarge = bias.isLarge();
        wasSmall = bias.isSmall();
        if (!isNew || !wasLarge && !wasSmall) return;
        flashTimer.reset();
        alarm.flash(wasLarge);
        matchLog.recordEvent(String.format(Locale.US, "aim corrected by %.1f deg", getBias()));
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

    /** False keeps it from looking for tags, for while it is normal that there are none. */
    void setSweepAllowed(boolean allowed) {
        sweepAllowed = allowed;
    }

    // ---- Questions

    /** The turret angle as if the odometry were right, in radians. */
    double getCorrectedAngle() {
        return shooter.getState() - bias.get();
    }

    /** Whether the turret still turns back after a sweep, so nothing should be fired yet. */
    boolean isComingBack() {
        return comingBack;
    }

    /** By how many degrees the camera corrects the aim. Positive is counterclockwise. */
    double getBias() {
        return Math.toDegrees(bias.get());
    }

    /** For telemetry: how the camera corrects the aim. */
    String getStatus() {
        if (sweep.isRunning()) return "LOOKING FOR TAGS";
        return String.format(Locale.US, "%s%.1f deg", bias.isLarge() ? "LARGE, " : "", getBias());
    }

    /** For telemetry: what the limit switch found wrong with the turret angle, or empty. */
    String getClipStatus() {
        return clipGuard.getStatus();
    }
}
