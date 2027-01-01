package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.GameState;
import org.firstinspires.ftc.teamcode.logging.MatchLog;
import org.firstinspires.ftc.teamcode.shooter.Shooter;
import org.firstinspires.ftc.teamcode.vision.GameStatus;
import org.firstinspires.ftc.teamcode.vision.TagLocalizer;

import java.util.Locale;

/**
 * Tells the follower where the robot is in TeleOp:
 * <ol><li>It starts where the last auto ended, see {@link LastAuto}. Without an auto, the position is unknown.</li>
 * <li>The first position that the camera measures replaces that one, without a warning.</li>
 * <li>After that it only compares the two. The alarm turns on when they do not match any more.</li></ol>
 * In autos it does nothing, as they start at a known place.
 */
class PositionFinder {
    /** What it does with the next position from the camera. LOOKING: takes it, as there is no other one. */
    private enum Step { OFF, LOOKING, CORRECTING, COMPARING }

    // Between the camera and the odometry, in inches and degrees. In the logs, 8 of 145 runs were off by more
    private static final double MAX_DISTANCE = 8, MAX_ANGLE = 8;

    private final Follower follower;
    private final Shooter shooter;
    private final GameStatus gameStatus;
    private final Alarm alarm;
    private final MatchLog matchLog;
    private final TagLocalizer localizer = new TagLocalizer();

    private Step step = Step.OFF;
    private boolean fromCamera = false; // The heading then depends on the turret angle
    private String status = "set by the program";
    private String error = ""; // How far it is from what the camera sees, or empty while they match

    PositionFinder(Follower follower, Shooter shooter, GameStatus gameStatus, Alarm alarm, MatchLog matchLog) {
        this.follower = follower;
        this.shooter = shooter;
        this.gameStatus = gameStatus;
        this.alarm = alarm;
        this.matchLog = matchLog;
    }

    /** Starts with the first step. */
    void start() {
        localizer.reset();
        if (!LastAuto.exists()) {
            step = Step.LOOKING;
            return;
        }
        follower.setPose(LastAuto.getPose());
        step = Step.CORRECTING;
        status = "from the end of the last auto";
    }

    /** Sets the position by hand. The camera does not replace it, as the robot stands at a place that is known exactly. */
    void set(Pose pose) {
        follower.setPose(pose);
        localizer.reset();
        step = Step.COMPARING;
        fromCamera = false;
        status = "set by hand";
        error = "";
    }

    /**
     * Call once per loop, after the camera was read, but not while the turret is being zeroed.
     * @return Whether it has just replaced the position
     */
    boolean update() {
        if (step == Step.OFF) return false;
        Pose odometry = follower.pose();
        Pose seen = localizer.update(gameStatus.getTags(), gameStatus.getFrameTime(), odometry, shooter.getState());
        if (seen == null) return false;
        if (step == Step.COMPARING) {
            compare(odometry, seen);
            return false;
        }
        follower.setPose(seen);
        step = Step.COMPARING;
        fromCamera = true;
        status = "from the camera, " + localizer.getTagCount() + " tags";
        matchLog.recordEvent(String.format(Locale.US, "camera position; was x %.1f y %.1f heading %.1f; %s",
                odometry.x(), odometry.y(), Math.toDegrees(odometry.heading()), status));
        return true;
    }

    /** Turns the alarm on once, until they match again. Does not change the position. */
    private void compare(Pose odometry, Pose seen) {
        double distance = Field.getDistance(odometry, seen);
        double turned = Math.abs(Math.toDegrees(Field.wrap(odometry.heading() - seen.heading())));
        if (distance <= MAX_DISTANCE && turned <= MAX_ANGLE) {
            error = "";
            return;
        }
        boolean isNew = error.isEmpty();
        error = String.format(Locale.US, "%.0f in and %.0f deg", distance, turned);
        if (!isNew) return;
        alarm.start();
        matchLog.recordEvent(String.format(Locale.US, "position off by %s; camera x %.1f y %.1f heading %.1f",
                error, seen.x(), seen.y(), Math.toDegrees(seen.heading())));
    }

    /**
     * Call when the limit switch has corrected the turret angle. A heading from the camera came from where the camera points and
     * that angle, so it was off by as much, the other way. The camera then measures again.
     * @param degrees How much was added to the turret angle
     */
    void correctTurret(double degrees) {
        if (!fromCamera) return;
        Pose pose = follower.pose();
        follower.setPose(new Pose(pose.x(), pose.y(), pose.heading() - Math.toRadians(degrees)));
        step = Step.CORRECTING;
        localizer.reset();
    }

    // ---- Questions

    /** Whether the position of the follower means nothing yet. */
    boolean isUnknown() {
        return step == Step.LOOKING;
    }

    /** Whether the camera sees tags, but needs more time. */
    boolean isMeasuring() {
        return localizer.isMeasuring();
    }

    /** Which side is up by the last position from the camera, or null if it did not see that hive. */
    GameState getState(boolean red) {
        return localizer.getState(red);
    }

    /** For telemetry: where the position is from, or what to do to get one. */
    String getStatus() {
        if (!isUnknown()) return status;
        if (isMeasuring()) return "SEES TAGS, STAND STILL";
        return "UNKNOWN. Drive until the camera at the back sees the tags of a hive, then stop";
    }

    /** For telemetry: how far the odometry is from what the camera sees, or empty while they match. */
    String getError() {
        return error;
    }
}
