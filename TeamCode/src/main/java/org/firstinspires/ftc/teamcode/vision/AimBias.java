package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.field.Field;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * How far the turret has to turn more than the odometry says, so that it points at the hive even if the odometry or the turret
 * angle is wrong. It compares where the camera sees the tags with where they should be. One tag is enough, and the robot may move
 * slowly, unlike for {@link TagLocalizer}.
 */
public class AimBias {
    private static final double MIN_CHANGE = Math.toRadians(2); // Smaller errors are left alone, as the pictures are not more exact
    private static final double LARGE = Math.toRadians(8);
    private static final int PICTURES = 5; // The middle one of these counts
    private static final double MAX_AGE = 1; // Seconds, of these pictures
    // A picture is about 0.1 s old, so the camera must not turn or move faster than this
    private static final double MAX_TURN_SPEED = Math.toRadians(15), MAX_SPEED = 12; // Per second, and in/s
    private static final double MIN_DISTANCE = 24; // Inches to a tag. Closer, a small error of the position is a large angle

    private final boolean isRed;
    private final List<Double> errors = new ArrayList<>(); // Of the latest pictures, the newest one last
    private final List<Double> times = new ArrayList<>(); // Of the errors, by the timer
    private final ElapsedTime timer = new ElapsedTime();
    private double bias = 0;
    private double measured = Double.NaN; // From the present picture alone
    private double lastFrameTime = Double.NaN;
    private double lastDirection = Double.NaN, lastTime;

    /** @param isRed Which hive counts. The tags of the other one are only used if none of this one are seen */
    public AimBias(boolean isRed) {
        this.isRed = isRed;
    }

    /**
     * Call once per loop.
     * @param frameTime Of the picture with these tags, to count each picture only once
     * @param turretAngle Relative to the robot, in radians
     * @param speed Of the robot, in in/s
     * @return Whether it changed the bias
     */
    public boolean update(List<LLResultTypes.FiducialResult> tags, double frameTime, Pose odometry, double turretAngle, double speed) {
        double now = timer.seconds(), direction = odometry.heading() + turretAngle;
        double turnSpeed = Math.abs(Field.wrap(direction - lastDirection)) / Math.max(now - lastTime, 0.001);
        lastDirection = direction;
        lastTime = now;
        boolean isNew = frameTime != lastFrameTime;
        lastFrameTime = frameTime;
        measured = measure(tags, odometry, turretAngle);

        while (!times.isEmpty() && now - times.get(0) > MAX_AGE) removeOldest();
        if (!isNew || !Double.isFinite(measured) || !(turnSpeed < MAX_TURN_SPEED) || !(speed < MAX_SPEED)) return false;
        errors.add(measured);
        times.add(now);
        if (errors.size() < PICTURES) return false;

        double middle = getMiddle();
        removeOldest();
        if (Math.abs(Field.wrap(middle - bias)) < MIN_CHANGE) return false;
        set(middle);
        return true;
    }

    private void removeOldest() {
        errors.remove(0);
        times.remove(0);
    }

    private double getMiddle() {
        List<Double> sorted = new ArrayList<>(errors);
        Collections.sort(sorted);
        return sorted.get(sorted.size() / 2);
    }

    /** The mean over the tags of one hive, or NaN without tags. */
    private double measure(List<LLResultTypes.FiducialResult> tags, Pose odometry, double turretAngle) {
        double own = measure(tags, odometry, turretAngle, isRed);
        return Double.isFinite(own) ? own : measure(tags, odometry, turretAngle, !isRed);
    }

    private static double measure(List<LLResultTypes.FiducialResult> tags, Pose odometry, double turretAngle, boolean red) {
        double x = 0, y = 0;
        for (LLResultTypes.FiducialResult tag : tags) {
            if (!TagLocalizer.isOnHive(tag.getFiducialId(), red)) continue;
            if (TagLocalizer.getDistance(tag.getFiducialId(), odometry) < MIN_DISTANCE) continue;
            double error = TagLocalizer.getBearingError(tag, odometry, turretAngle);
            x += Math.cos(error);
            y += Math.sin(error);
        }
        return x == 0 && y == 0 ? Double.NaN : Math.atan2(y, x);
    }

    /** Sets the bias at once, in radians. */
    public void set(double newBias) {
        bias = Field.wrap(newBias);
        errors.clear();
        times.clear();
    }

    /** For when the position or the turret angle was corrected in another way. */
    public void reset() {
        set(0);
    }

    /** In radians. Positive is counterclockwise. */
    public double get() {
        return bias;
    }

    /** What the present picture alone says, in radians, or NaN if it has no tags to tell. */
    public double getMeasured() {
        return measured;
    }

    /** Whether the bias is so large that something must be wrong. */
    public boolean isLarge() {
        return Math.abs(bias) >= LARGE;
    }

    /** Whether there is a bias at all. */
    public boolean isSmall() {
        return !isLarge() && Math.abs(bias) >= MIN_CHANGE;
    }
}
