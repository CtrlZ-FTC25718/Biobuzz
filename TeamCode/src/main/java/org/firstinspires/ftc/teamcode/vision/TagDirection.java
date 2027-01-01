package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.field.Field;

/** Remembers in which direction the camera saw the tags of a hive. Works without knowing where the robot is. */
public class TagDirection {
    private static final double LOST_SECONDS = 1;
    private static final double MAX_OFF_CENTER = Math.toRadians(12); // All tags of a cell are in view up to there

    private final ElapsedTime seenTimer = new ElapsedTime(); // Time since tags were seen
    private double direction = Double.NaN; // NaN until tags are seen
    private double lastFrameTime = Double.NaN;

    /**
     * Call once per loop, after the camera was read. Only changes the direction if no tag is near it, as the turret must stand still
     * to measure the position.
     * @param cameraDirection Where the turret points, by the odometry and in radians
     */
    public void update(GameStatus gameStatus, double cameraDirection) {
        if (gameStatus.getFrameTime() == lastFrameTime) return;
        lastFrameTime = gameStatus.getFrameTime();
        double x = 0, y = 0;
        boolean centered = false;
        for (LLResultTypes.FiducialResult tag : gameStatus.getTags()) {
            if (!TagLocalizer.isOnHive(tag.getFiducialId())) continue;
            double bearing = TagLocalizer.getBearing(tag);
            x += Math.cos(bearing);
            y += Math.sin(bearing);
            centered |= Math.abs(Field.wrap(cameraDirection + bearing - direction)) < MAX_OFF_CENTER;
        }
        if (x == 0 && y == 0) return; // No tags
        seenTimer.reset();
        if (!centered) direction = cameraDirection + Math.atan2(y, x);
    }

    /** Whether tags were seen in the last second. */
    public boolean isKnown() {
        return Double.isFinite(direction) && seenTimer.seconds() < LOST_SECONDS;
    }

    /** By the odometry, in radians. Only means something while isKnown(). */
    public double get() {
        return direction;
    }
}
