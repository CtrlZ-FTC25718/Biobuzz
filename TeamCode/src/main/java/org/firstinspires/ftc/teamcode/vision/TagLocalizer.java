package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.GameState;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;

/**
 * Finds out where the robot is on the field from the AprilTags that the camera on the turret sees, on both hives.
 *
 * <ol><li>While the robot and the turret stand still, it collects in which direction the camera sees each tag, and takes the mean.
 *    Tags that only show up in some of the pictures therefore also help.</li>
 * <li>The height of each tag is known, so its direction tells where it is over the floor.</li>
 * <li>These places are turned and moved until they fit the real places of the tags, which gives the place of the camera.</li>
 * <li>A tag is lower when its cell is down. All combinations of raised and lowered cells are tried, and the best fit counts.
 *    With the wrong one, the tags seem much closer together or farther apart than they are.</li></ol>
 * <p>
 * It uses only the directions of the tags, so it does not depend on the 3D settings of the Limelight.
 */
public class TagLocalizer {
    // The hive, in inches, from the competition manual. Tags are on the bottom of the cells, in a row along x
    private static final double HIVE_X = 12.75; // From the field center to the middle of each hive
    private static final double PIVOT_HEIGHT = 43.95;
    private static final double TILT = Math.toRadians(30); // Of the arm that holds the cells, up or down
    private static final double TAG_ALONG_ARM = 14.27, TAG_BELOW_ARM = 1.6; // From the pivot, while the arm is level
    private static final double[] TAG_OFFSETS = {-6.5, -2.75, 2.75, 6.5}; // Along the row, by ID

    // The camera, fitted to the run logs of December 27 to 31 (4661 pictures in 170 runs). Fit it again after moving the camera
    private static final double CAMERA_HEIGHT = 14.97;
    private static final double CAMERA_PITCH = Math.toRadians(48.12), CAMERA_ROLL = Math.toRadians(0.70);
    private static final double CAMERA_FORWARD = -5.42, CAMERA_LEFT = -0.92; // From the turret axis, turning with the turret
    private static final double TURRET_FORWARD = -2.30, TURRET_LEFT = -0.91; // From the odometry center to the turret axis

    // When the result counts, in inches
    static final int MIN_PICTURES = 10; // With tags. About 0.5 s
    private static final int MIN_SIGHTINGS = 3; // Of each tag
    private static final double MIN_SPREAD = 9; // Between the outermost tags. Closer together, they tell little about the heading
    private static final double MAX_ERROR = 0.7; // Of the fit. 99% of the pictures in the logs were better
    private static final double MIN_WRONG_ERROR = 1.0; // Of the second best combination, or it is not clear which one is right
    private static final double WALL = 7; // The center of the robot can't be closer to a wall

    // Standing still
    private static final double STILL_INCHES = 0.5, STILL_ANGLE = Math.toRadians(1);
    private static final double STILL_SECONDS = 0.15; // Longer than a picture takes to arrive
    private static final double MAX_TAG_CHANGE = 1.5; // Degrees. A tag that moves by more shows that the hive or the robot moves

    /** One tag: the mean of the directions in which it was seen, in degrees from the middle of the picture. */
    private static class Sighting {
        final int id;
        int count = 0;
        double right = 0, up = 0;

        Sighting(int id) {
            this.id = id;
        }

        void add(double newRight, double newUp) {
            count++;
            right += (newRight - right) / count;
            up += (newUp - up) / count;
        }
    }

    /** The place of the camera, and which cells were up. */
    private static class Fix {
        double x, y, heading;
        double error;
        boolean redNorthUp, blueNorthUp;
    }

    private final Map<Integer, Sighting> sightings = new TreeMap<>(); // By tag ID, since the robot stopped
    private int pictures = 0; // With tags, since the robot stopped
    private Fix result; // The last one that counted
    private boolean sawRed, sawBlue; // Whether tags of that hive were part of it
    private int tagCount = 0; // Part of it
    private double lastFrameTime = Double.NaN;

    private Pose stillPose; // Odometry when the robot stopped
    private double stillCamera; // Direction of the camera then
    private final ElapsedTime stillTimer = new ElapsedTime();

    /** Forgets all pictures so far. */
    public void reset() {
        sightings.clear();
        pictures = 0;
        stillPose = null;
    }

    /**
     * Call once per loop.
     * @param frameTime Of the picture with these tags, to count each picture only once
     * @param odometry Present position by odometry. It may be wrong, as it only tells whether the robot stands still
     * @param turretAngle Relative to the robot, in radians
     * @return The present position, once enough pictures tell it clearly, or null
     */
    public Pose update(List<LLResultTypes.FiducialResult> tags, double frameTime, Pose odometry, double turretAngle) {
        boolean isNew = frameTime != lastFrameTime;
        lastFrameTime = frameTime;
        if (!isStill(odometry, turretAngle) || !isNew || !addPicture(tags) || pictures < MIN_PICTURES) return null;

        Fix fix = findCamera();
        if (fix == null) return null;
        Pose robot = getRobot(fix, turretAngle);
        if (!isInField(robot)) return null;
        result = fix;
        return robot;
    }

    /** Whether it sees tags and the robot stands still, but it needs more pictures. */
    public boolean isMeasuring() {
        return pictures > 0;
    }

    /** How many tags the last result was made from. */
    public int getTagCount() {
        return tagCount;
    }

    /** Which cell of a hive is up, or null if no tag of it was seen. */
    public GameState getState(boolean red) {
        if (result == null || !(red ? sawRed : sawBlue)) return null;
        if (red) return result.redNorthUp ? GameState.RED_NORTH : GameState.RED_SOUTH;
        return result.blueNorthUp ? GameState.BLUE_NORTH : GameState.BLUE_SOUTH;
    }

    // ---- Collecting

    /** Returns whether the picture had tags of a hive. */
    private boolean addPicture(List<LLResultTypes.FiducialResult> tags) {
        boolean any = false;
        for (LLResultTypes.FiducialResult tag : tags) {
            int id = tag.getFiducialId();
            if (!isOnHive(id)) continue;
            double right = tag.getTargetXDegrees(), up = tag.getTargetYDegrees();
            Sighting sighting = sightings.get(id);
            if (sighting != null && Math.hypot(right - sighting.right, up - sighting.up) > MAX_TAG_CHANGE) {
                sightings.clear(); // Starts again
                pictures = 0;
                sighting = null;
            }
            if (sighting == null) {
                sighting = new Sighting(id);
                sightings.put(id, sighting);
            }
            sighting.add(right, up);
            any = true;
        }
        if (any) pictures++;
        return any;
    }

    /** Whether the robot and the turret have stood still for longer than a picture takes to arrive. Forgets the pictures if not. */
    private boolean isStill(Pose odometry, double turretAngle) {
        double camera = odometry.heading() + turretAngle;
        boolean moved = stillPose == null
                || !(Field.getDistance(odometry, stillPose) < STILL_INCHES)
                || !(Math.abs(Field.wrap(camera - stillCamera)) < STILL_ANGLE);
        if (moved) {
            reset();
            stillPose = odometry;
            stillCamera = camera;
            stillTimer.reset();
        }
        return stillTimer.seconds() > STILL_SECONDS;
    }

    // ---- Calculating

    /** Where the camera is and where it points, or null if the tags do not tell it clearly. */
    private Fix findCamera() {
        List<Sighting> tags = new ArrayList<>();
        boolean red = false, blue = false;
        double minX = Double.POSITIVE_INFINITY, maxX = Double.NEGATIVE_INFINITY;
        for (Sighting tag : sightings.values()) {
            if (tag.count < MIN_SIGHTINGS) continue;
            tags.add(tag);
            if (isRed(tag.id)) red = true;
            else blue = true;
            minX = Math.min(minX, getTagX(tag.id));
            maxX = Math.max(maxX, getTagX(tag.id));
        }
        if (tags.isEmpty() || maxX - minX < MIN_SPREAD) return null;

        Fix best = null;
        double secondError = Double.POSITIVE_INFINITY;
        for (int i = 0; i < 4; i++) {
            boolean redNorthUp = (i & 1) == 0, blueNorthUp = (i & 2) == 0;
            if (!red && !redNorthUp || !blue && !blueNorthUp) continue; // Makes no difference without tags of that hive
            Fix fix = fit(tags, redNorthUp, blueNorthUp);
            if (best == null || fix.error < best.error) {
                if (best != null) secondError = best.error;
                best = fix;
            } else {
                secondError = Math.min(secondError, fix.error);
            }
        }
        if (!(best.error < MAX_ERROR) || secondError < Math.max(MIN_WRONG_ERROR, 2 * best.error)) return null;
        sawRed = red;
        sawBlue = blue;
        tagCount = tags.size();
        return best;
    }

    /** Turns and moves the tags, as the camera sees them from above, until they are as close as possible to their real places. */
    private static Fix fit(List<Sighting> tags, boolean redNorthUp, boolean blueNorthUp) {
        int n = tags.size();
        double[][] seen = new double[n][], real = new double[n][];
        double[] seenMean = new double[2], realMean = new double[2];
        for (int i = 0; i < n; i++) {
            int id = tags.get(i).id;
            boolean up = isNorth(id) == (isRed(id) ? redNorthUp : blueNorthUp);
            double height = getTagHeight(up);
            real[i] = new double[]{getTagX(id), getTagY(id, up)};
            seen[i] = getFloorPlace(tags.get(i).right, tags.get(i).up, height - CAMERA_HEIGHT);
            for (int k = 0; k < 2; k++) {
                seenMean[k] += seen[i][k] / n;
                realMean[k] += real[i][k] / n;
            }
        }

        // The rotation with the least squared distances
        double along = 0, across = 0;
        for (int i = 0; i < n; i++) {
            double sx = seen[i][0] - seenMean[0], sy = seen[i][1] - seenMean[1];
            double rx = real[i][0] - realMean[0], ry = real[i][1] - realMean[1];
            along += sx * rx + sy * ry;
            across += sx * ry - sy * rx;
        }
        Fix fix = new Fix();
        fix.redNorthUp = redNorthUp;
        fix.blueNorthUp = blueNorthUp;
        fix.heading = Math.atan2(across, along);
        double cos = Math.cos(fix.heading), sin = Math.sin(fix.heading);
        fix.x = realMean[0] - cos * seenMean[0] + sin * seenMean[1];
        fix.y = realMean[1] - sin * seenMean[0] - cos * seenMean[1];

        double squares = 0;
        for (int i = 0; i < n; i++) {
            double dx = fix.x + cos * seen[i][0] - sin * seen[i][1] - real[i][0];
            double dy = fix.y + sin * seen[i][0] + cos * seen[i][1] - real[i][1];
            squares += dx * dx + dy * dy;
        }
        fix.error = Math.sqrt(squares / n);
        return fix;
    }

    /**
     * How far a tag at this height above the camera is in front of it and to its left, along the floor.
     * @param rightDegrees From the middle of the picture, like upDegrees
     */
    private static double[] getFloorPlace(double rightDegrees, double upDegrees, double height) {
        double right = Math.tan(Math.toRadians(rightDegrees)), up = Math.tan(Math.toRadians(upDegrees));
        double levelRight = right * Math.cos(CAMERA_ROLL) - up * Math.sin(CAMERA_ROLL);
        double levelUp = right * Math.sin(CAMERA_ROLL) + up * Math.cos(CAMERA_ROLL);
        double forward = Math.cos(CAMERA_PITCH) - levelUp * Math.sin(CAMERA_PITCH);
        double rise = Math.sin(CAMERA_PITCH) + levelUp * Math.cos(CAMERA_PITCH);
        return new double[]{forward * height / rise, -levelRight * height / rise};
    }

    private static boolean isRed(int id) {
        return id < 38;
    }

    /** Whether the tag is on the north cell of its hive. */
    private static boolean isNorth(int id) {
        return id < 34 || id >= 42;
    }

    private static double getTagHeight(boolean up) {
        double angle = up ? TILT : -TILT;
        return PIVOT_HEIGHT + TAG_ALONG_ARM * Math.sin(angle) - TAG_BELOW_ARM * Math.cos(angle);
    }

    private static double getTagY(int id, boolean up) {
        double angle = up ? TILT : -TILT;
        double fromPivot = TAG_ALONG_ARM * Math.cos(angle) + TAG_BELOW_ARM * Math.sin(angle);
        return Field.HIVE_Y + (isNorth(id) ? fromPivot : -fromPivot);
    }

    private static double getTagX(int id) {
        double hive = isRed(id) ? Field.CENTER - HIVE_X : Field.CENTER + HIVE_X;
        double offset = TAG_OFFSETS[(id - 30) % 4];
        return isNorth(id) ? hive - offset : hive + offset; // The south cell is the north one, turned around
    }

    /** From the camera to the odometry center of the robot. */
    private static Pose getRobot(Fix camera, double turretAngle) {
        double heading = camera.heading - turretAngle;
        double cos = Math.cos(camera.heading), sin = Math.sin(camera.heading);
        double turretX = camera.x - CAMERA_FORWARD * cos + CAMERA_LEFT * sin;
        double turretY = camera.y - CAMERA_FORWARD * sin - CAMERA_LEFT * cos;
        return new Pose(turretX - TURRET_FORWARD * Math.cos(heading) + TURRET_LEFT * Math.sin(heading),
                turretY - TURRET_FORWARD * Math.sin(heading) - TURRET_LEFT * Math.cos(heading), Field.wrap(heading));
    }

    // ---- For the aim, with single tags. Only raised cells, which makes less than a degree of difference

    static boolean isOnHive(int id, boolean red) {
        return isOnHive(id) && isRed(id) == red;
    }

    /** Whether this tag is on one of the hives. */
    public static boolean isOnHive(int id) {
        return id >= 30 && id <= 45;
    }

    /** From the robot to the tag along the floor, in inches. */
    static double getDistance(int id, Pose robot) {
        return Math.hypot(getTagX(id) - robot.x(), getTagY(id, true) - robot.y());
    }

    /** How much farther counterclockwise the camera sees a tag than the odometry and the turret angle say, in radians. */
    static double getBearingError(LLResultTypes.FiducialResult tag, Pose odometry, double turretAngle) {
        int id = tag.getFiducialId();
        double cos = Math.cos(odometry.heading()), sin = Math.sin(odometry.heading());
        double axisX = odometry.x() + TURRET_FORWARD * cos - TURRET_LEFT * sin;
        double axisY = odometry.y() + TURRET_FORWARD * sin + TURRET_LEFT * cos;
        double expected = Math.atan2(getTagY(id, true) - axisY, getTagX(id) - axisX) - odometry.heading() - turretAngle;
        return Field.wrap(getBearing(tag) - expected);
    }

    /** Where the turret axis sees a tag, in radians counterclockwise from where the turret points. */
    public static double getBearing(LLResultTypes.FiducialResult tag) {
        double[] fromCamera = getFloorPlace(tag.getTargetXDegrees(), tag.getTargetYDegrees(), getTagHeight(true) - CAMERA_HEIGHT);
        return Math.atan2(CAMERA_LEFT + fromCamera[1], CAMERA_FORWARD + fromCamera[0]);
    }

    private static boolean isInField(Pose pose) {
        double max = Field.SIZE - WALL;
        return pose.x() > WALL && pose.x() < max && pose.y() > WALL && pose.y() < max;
    }
}
