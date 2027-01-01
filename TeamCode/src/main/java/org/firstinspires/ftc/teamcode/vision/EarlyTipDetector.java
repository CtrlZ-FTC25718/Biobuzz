package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.teamcode.field.Field;

import java.util.List;

/**
 * The faster but less certain tip detection of {@link GameStatus}, which also works while driving and near the hive. It uses one of
 * two signs that the cell on the side of the robot has gone down, depending on where the robot is:
 * <ul><li>Around the first flower: two tags stay visible, but are lower in the picture than on a raised cell.</li>
 * <li>Anywhere else: the tags are missing although the camera points at them.</li></ul>
 */
class EarlyTipDetector {
    // Where the tags of a raised cell are: inches from Field.HIVE_Y, height, and tilt from facing down
    private static final double RAISED_TAG_Y = 16.5, RAISED_TAG_HEIGHT = 44.8, RAISED_TAG_TILT = Math.toRadians(28);
    private static final double CAMERA_HEIGHT = 14;

    // Missing tags
    private static final double MISSING_SECONDS = 0.4; // The longest gap without a tip was 0.28 s in the logs of December 27
    private static final double MAX_OFF_CENTER = Math.toRadians(18);
    private static final double MAX_TAG_ANGLE = Math.toRadians(58); // Seen more from the side than this, a tag may not be recognized
    private static final double MIN_ELEVATION = Math.toRadians(30), MAX_ELEVATION = Math.toRadians(62); // In the picture

    // Low tags. This is how far they are below their calculated elevation, in degrees: 44 to 50 before a tip and 57 to 60 after
    // one, in the logs of December 29. Depends on how the camera is mounted. Only measured for blue.
    private static final double LOW_TAG = 54;
    private static final double LOW_SECONDS = 0.2;
    private static final double OUTER_TAG_LOWER = 3; // The outer tag is always higher in the picture than the inner one by this

    private final Limelight3A camera;
    private final boolean isRed;
    private final double hiveX;
    private final int outerLowTag, innerLowTag; // The two tags for LOW_TAG

    private double missingSeconds = 0; // Only counts while the camera should see the tags
    private boolean missingInSouth = false; // On which side of the hive that is
    private double lowSeconds = 0; // How long the two tags have been too low for a raised cell

    EarlyTipDetector(Limelight3A camera, boolean isRed, double hiveX) {
        this.camera = camera;
        this.isRed = isRed;
        this.hiveX = hiveX;
        outerLowTag = isRed ? 34 : 42;
        innerLowTag = isRed ? 35 : 43;
    }

    /** Whether the cell seems to have gone down. Goes back to false when the tags show up again. */
    boolean seesTip() {
        return missingSeconds > MISSING_SECONDS || lowSeconds > LOW_SECONDS;
    }

    double getMissingSeconds() {
        return missingSeconds;
    }

    double getLowSeconds() {
        return lowSeconds;
    }

    // ---- Around the first flower

    /** Where LOW_TAG was measured: around the east flower for blue. The same place for red is around the west flower. */
    boolean isAtFirstFlower(Pose pose) {
        double x = isRed ? Field.SIZE - pose.x() : pose.x();
        double y = isRed ? Field.SIZE - pose.y() : pose.y();
        return x > 108 && x < 132 && y > 90 && y < 108;
    }

    /** Counts how long the tags are too low. Missing ones tell nothing here, as they may be hidden before a tip. */
    void watchLowTags(List<LLResultTypes.FiducialResult> tags, Pose pose, double dt) {
        missingSeconds = 0;
        double tagY = getLowTagY(tags);
        if (Double.isNaN(tagY)) return; // Keeps the last result
        double ground = Math.hypot(pose.x() - hiveX, Math.abs(pose.y() - Field.HIVE_Y) - RAISED_TAG_Y);
        double elevation = Math.toDegrees(Math.atan2(RAISED_TAG_HEIGHT - CAMERA_HEIGHT, ground));
        // Counts down again instead of restarting, as single pictures are off while the robot moves fast
        double change = elevation - tagY > LOW_TAG ? dt : -dt;
        lowSeconds = Math.max(0, Math.min(2 * LOW_SECONDS, lowSeconds + change));
    }

    /** Height of one of the two tags in the picture, in degrees. NaN if not seen. */
    private double getLowTagY(List<LLResultTypes.FiducialResult> tags) {
        double tagY = Double.NaN;
        for (LLResultTypes.FiducialResult tag : tags) {
            int id = tag.getFiducialId();
            if (id == outerLowTag) tagY = tag.getTargetYDegrees() - OUTER_TAG_LOWER;
            else if (id == innerLowTag) tagY = tag.getTargetYDegrees();
        }
        return tagY;
    }

    // ---- Anywhere else

    /**
     * Counts how long the tags of the cell on the side of the robot are missing. While that cell is up, they should be visible
     * from most places on that side, also while driving. After a tip they are edge-on.
     * @param seen Whether the camera sees any of them
     */
    void watchMissingTags(boolean seen, Pose pose, double turretAngle, double dt) {
        lowSeconds = 0;
        boolean inSouth = pose.y() < Field.HIVE_Y;
        if (inSouth != missingInSouth || seen) {
            missingInSouth = inSouth;
            missingSeconds = 0;
        } else if (camera.isConnected() && isRaisedTagInView(pose, turretAngle, inSouth)) {
            missingSeconds += dt; // Pauses while the camera could not see them anyway
        }
    }

    /** Whether the camera would see the tags of the cell on this side if it was up. False for an invalid pose. */
    private boolean isRaisedTagInView(Pose pose, double turretAngle, boolean inSouth) {
        double dx = pose.x() - hiveX, dy = Math.abs(pose.y() - Field.HIVE_Y) - RAISED_TAG_Y; // From the tags to the robot
        double height = RAISED_TAG_HEIGHT - CAMERA_HEIGHT, ground = Math.hypot(dx, dy);
        double tagAngle = Math.acos((dy * Math.sin(RAISED_TAG_TILT) + height * Math.cos(RAISED_TAG_TILT)) / Math.hypot(ground, height));
        double elevation = Math.atan2(height, ground);
        double bearing = Math.atan2(inSouth ? dy : -dy, -dx);
        double offCenter = Field.wrap(pose.heading() + turretAngle - bearing);

        boolean facesCamera = tagAngle < MAX_TAG_ANGLE;
        boolean inPicture = Math.abs(offCenter) < MAX_OFF_CENTER && elevation > MIN_ELEVATION && elevation < MAX_ELEVATION;
        return facesCamera && inPicture;
    }
}
