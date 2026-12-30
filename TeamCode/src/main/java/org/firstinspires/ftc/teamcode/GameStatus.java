package org.firstinspires.ftc.teamcode;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

/**
 * Implementation of Limelight3A for BioBuzz Field State Eval. The camera should turn with the turret.
 * Both tag clusters of a hive face the side of its raised cell. From far enough away, seeing any of
 * them means the cell on the robot's side is up. After a tip they all turn away, so a tip shows as
 * the tags disappearing while the camera still points at the hive.
 *
 * @author Ctrl+Z
 * @version 3.0
 */
public class GameStatus {

    private static final String LOG = "GameStatus"; // Search for this in the robot controller log
    private static final double HIVE_Y = 72; // Pivot line, inches
    private static final double FIELD_SIZE = 144;
    private static final double RED_HIVE_X = 60, BLUE_HIVE_X = 84;
    private static final double MIN_DISTANCE = 36; // Closer than this, tags may be visible in both states. Here they are edge-on after a tip
    private static final double TIP_SECONDS = 0.8; // Longer than a ball or robot briefly blocks the view
    private static final double MAX_OFF_CENTER = Math.toRadians(25); // The camera sees 27 degrees to each side
    private static final double SAME_AREA = 4; // Missing tags only count this close to where some were seen

    // For seesTip(). Where the tags of a raised cell are: inches from the pivot line, height, and tilt from facing down.
    private static final double RAISED_TAG_Y = 16.5, RAISED_TAG_HEIGHT = 44.8, RAISED_TAG_TILT = Math.toRadians(28);
    private static final double CAMERA_HEIGHT = 14;
    private static final double EARLY_TIP_SECONDS = 0.4; // The longest gap without a tip was 0.28 s in the logs of December 27
    private static final double MAX_TAG_OFF_CENTER = Math.toRadians(18);
    private static final double MAX_TAG_ANGLE = Math.toRadians(58); // Seen more from the side than this, a tag may not be recognized
    private static final double MIN_TAG_ELEVATION = Math.toRadians(30), MAX_TAG_ELEVATION = Math.toRadians(62); // In the picture

    // Also for seesTip(). Around the east flower, blue tags 42 and 43 stay visible after a tip, but lower in the picture. This is
    // how far they are below their calculated elevation, in degrees: 44 to 50 before a tip and 57 to 60 after one, in the
    // logs of December 29. Depends on how the camera is mounted. Red uses the same around the west flower with tags 34 and
    // 35, which are in the same places after turning the field by half a turn. Not measured there yet.
    private static final double LOW_TAG = 54;
    private static final double OUTER_TAG_LOWER = 3; // Tag 42 (or 34) is always higher in the picture than 43 (or 35) by this
    private static final double LOW_TAG_SECONDS = 0.2;

    // Attributes
    private final Limelight3A camera;
    private final GameState southState;
    private final GameState northState;
    private final double hiveX;
    private final boolean red;
    private final int outerLowTag, innerLowTag; // The two tags for LOW_TAG

    private List<Integer> detectedList = new ArrayList<>();
    private double tagY = Double.NaN; // Height of outerLowTag or innerLowTag in the picture, in degrees, or NaN
    private final List<double[]> seenFrom = new ArrayList<>(); // Places that saw tags
    private final List<double[]> expectedFrom = new ArrayList<>(); // Other places that should see tags, see expectTagsAt()
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double missingSeconds = 0; // Only counts while the camera should see the tags
    private boolean south = false; // On which side of the hive line the tags are missing
    private double nearMissingSeconds = 0; // The same for the tags of the cell on the side of the robot, from anywhere
    private boolean nearSouth = false; // On which side of the hive line that is
    private double lowTagSeconds = 0; // How long these two tags are too low for a raised cell
    private boolean sawTags = false;
    private boolean tipped = false;
    private double offCenter = Double.NaN; // Angle from the hive to where the camera points
    private final boolean pipelineSet;
    private final ExecutorService snapshots = Executors.newSingleThreadExecutor(); // Slow requests

    public GameStatus(HardwareMap hardwareMap, String color) {

        this.camera = hardwareMap.get(Limelight3A.class, "limelight");
        this.red = color.equals("Red");
        this.outerLowTag = red ? 34 : 42;
        this.innerLowTag = red ? 35 : 43;
        this.southState = red ? GameState.RED_SOUTH : GameState.BLUE_SOUTH;
        this.northState = red ? GameState.RED_NORTH : GameState.BLUE_NORTH;
        this.hiveX = red ? RED_HIVE_X : BLUE_HIVE_X;

        // Camera Initialization
        this.pipelineSet = this.camera.pipelineSwitch(0);
        this.camera.start();
    }

    private void updateDetected() {

        this.detectedList = new ArrayList<>();
        this.tagY = Double.NaN;

        LLResult result = this.camera.getLatestResult();

        if (!this.camera.isConnected() || result == null || !result.isValid()) {
            return;
        }

        for (LLResultTypes.FiducialResult fr : result.getFiducialResults()) {
            this.detectedList.add(fr.getFiducialId());
            if (fr.getFiducialId() == this.outerLowTag) this.tagY = fr.getTargetYDegrees() - OUTER_TAG_LOWER;
            else if (fr.getFiducialId() == this.innerLowTag) this.tagY = fr.getTargetYDegrees();
        }
    }

    /**
     * Call once per loop.
     * @param pose Robot pose, in inches and radians
     * @param turretAngle Turret angle relative to the robot (radians)
     * @return The current state, or null if it can't be told right now
     */
    public GameState update(Pose pose, double turretAngle) {

        double dt = Math.min(this.loopTimer.seconds(), 0.25);
        this.loopTimer.reset();
        this.updateDetected();

        double hiveBearing = Math.atan2(HIVE_Y - pose.y(), this.hiveX - pose.x());
        this.offCenter = Math.IEEEremainder(pose.heading() + turretAngle - hiveBearing, 2 * Math.PI);

        this.watchNearCell(pose, turretAngle, dt);

        double fromHive = pose.y() - HIVE_Y;
        if (!(Math.abs(fromHive) >= MIN_DISTANCE)) { // Also true for an invalid pose
            return null;
        }
        if (fromHive < 0 != this.south) { // Tags that were missing on the other side tell nothing about this one
            this.south = fromHive < 0;
            this.missingSeconds = 0;
        }
        GameState nearState = fromHive < 0 ? this.southState : this.northState;
        GameState farState = fromHive < 0 ? this.northState : this.southState;

        if (this.southState.isState(this.detectedList) || this.northState.isState(this.detectedList)) {
            if (!this.sawTags || this.missingSeconds > 0.5) {
                this.log("sees tags " + this.detectedList, pose, turretAngle);
            }
            this.sawTags = true;
            this.tipped = false;
            this.missingSeconds = 0;
            if (!this.isNearSeen(pose, SAME_AREA / 4)) {
                this.seenFrom.add(new double[]{pose.x(), pose.y()});
            }
            return nearState;
        }

        // Pause rather than restart the count while the camera can't tell, or it would never finish
        if (!this.camera.isConnected() || Math.abs(this.offCenter) > MAX_OFF_CENTER || !this.shouldSeeTags(pose)) {
            return null;
        }

        this.missingSeconds += dt;
        if (this.missingSeconds <= TIP_SECONDS) return null;
        if (!this.tipped) this.log("no tags for " + TIP_SECONDS + " s: " + farState, pose, turretAngle);
        this.tipped = true;
        return farState;
    }

    /**
     * Counts how long the tags of the cell on the side of the robot are missing. While that cell is up, they should be
     * visible from most places on that side, also closer than MIN_DISTANCE and while driving. After a tip they are edge-on.
     */
    private void watchNearCell(Pose pose, double turretAngle, double dt) {
        if (isAtFirstFlower(pose)) { // Tags may be missing here before a tip, and visible after it
            this.nearMissingSeconds = 0;
            if (Double.isNaN(this.tagY)) return; // Keeps the last result
            double elevation = Math.toDegrees(Math.atan2(RAISED_TAG_HEIGHT - CAMERA_HEIGHT,
                    Math.hypot(pose.x() - this.hiveX, Math.abs(pose.y() - HIVE_Y) - RAISED_TAG_Y)));
            // Counts down again instead of restarting, as single pictures are off while the robot moves fast
            double change = elevation - this.tagY > LOW_TAG ? dt : -dt;
            this.lowTagSeconds = Math.max(0, Math.min(2 * LOW_TAG_SECONDS, this.lowTagSeconds + change));
            return;
        }
        this.lowTagSeconds = 0;

        boolean south = pose.y() < HIVE_Y;
        if (south != this.nearSouth || (south ? this.southState : this.northState).isState(this.detectedList)) {
            this.nearSouth = south;
            this.nearMissingSeconds = 0;
            return;
        }
        double dx = pose.x() - this.hiveX, dy = Math.abs(pose.y() - HIVE_Y) - RAISED_TAG_Y; // From the tags to the robot
        double height = RAISED_TAG_HEIGHT - CAMERA_HEIGHT, ground = Math.hypot(dx, dy);
        double tagAngle = Math.acos((dy * Math.sin(RAISED_TAG_TILT) + height * Math.cos(RAISED_TAG_TILT)) / Math.hypot(ground, height));
        double elevation = Math.atan2(height, ground);
        double bearing = Math.atan2(south ? dy : -dy, -dx);
        double offTag = Math.IEEEremainder(pose.heading() + turretAngle - bearing, 2 * Math.PI);
        // Pauses while the camera could not see them anyway. Written so that an invalid pose also does.
        if (this.camera.isConnected() && tagAngle < MAX_TAG_ANGLE && Math.abs(offTag) < MAX_TAG_OFF_CENTER
                && elevation > MIN_TAG_ELEVATION && elevation < MAX_TAG_ELEVATION) {
            this.nearMissingSeconds += dt;
        }
    }

    /** Where LOW_TAG was measured, around the east flower for blue. The same place for red is around the west flower. */
    private boolean isAtFirstFlower(Pose pose) {
        double x = this.red ? FIELD_SIZE - pose.x() : pose.x(), y = this.red ? FIELD_SIZE - pose.y() : pose.y();
        return x > 108 && x < 132 && y > 90 && y < 108;
    }

    /**
     * Whether the cell on the side of the robot seems to have gone down, also while driving and near the hive. Faster but
     * less certain than update(), and does not change what that returns. Goes back to false when the tags show up again.
     */
    public boolean seesTip() {
        return this.sawTags && (this.nearMissingSeconds > EARLY_TIP_SECONDS || this.lowTagSeconds > LOW_TAG_SECONDS);
    }

    /**
     * A place from where tags are visible while the cell on that side is up. Missing tags there then mean that the
     * other side is up, even if the robot was never there before, but only if it saw tags somewhere in this run.
     */
    public void expectTagsAt(Pose pose) {
        this.expectedFrom.add(new double[]{pose.x(), pose.y()});
    }

    private boolean shouldSeeTags(Pose pose) {
        return this.isNearSeen(pose, SAME_AREA) || this.sawTags && isNear(this.expectedFrom, pose, SAME_AREA);
    }

    private boolean isNearSeen(Pose pose, double distance) {
        return isNear(this.seenFrom, pose, distance);
    }

    private static boolean isNear(List<double[]> places, Pose pose, double distance) {
        for (double[] place : places) {
            if (Math.hypot(pose.x() - place[0], pose.y() - place[1]) <= distance) return true;
        }
        return false;
    }

    public boolean isConnected() {
        return this.camera.isConnected();
    }

    /** All tag IDs in the latest camera result. */
    public List<Integer> getDetected() {
        return this.detectedList;
    }

    /** For telemetry: what the camera sees, or why it sees nothing. */
    public String getSummary() {
        if (!this.camera.isConnected()) return "CAMERA NOT CONNECTED";
        if (!this.sawTags) {
            return "NONE SEEN YET, can't detect a tip. Pipeline type: " + this.camera.getLatestResult().getPipelineType();
        }
        return String.format("%s, missing for %.1f s", this.detectedList, this.missingSeconds);
    }

    /** Column names for getLogRow(). */
    public static final String LOG_HEADER = "usbLink,connected,sinceUpdateMs,frameTime,valid,pipeline,type,"
            + "tags(id:tx:ty:area),offCenterDeg,nearSeen,missingSeconds,sawTags,tipped,nearMissingSeconds,lowTagSeconds";

    /** Everything the tip detection is based on, so a wrong decision can be traced afterwards. */
    public String getLogRow(Pose pose) {
        LLResult result = this.camera.getLatestResult();
        StringBuilder tags = new StringBuilder();
        if (result.isValid()) {
            for (LLResultTypes.FiducialResult fr : result.getFiducialResults()) {
                tags.append(String.format(Locale.US, "%d:%.1f:%.1f:%.4f ", fr.getFiducialId(),
                        fr.getTargetXDegrees(), fr.getTargetYDegrees(), fr.getTargetArea()));
            }
        }
        // The first column tells a lost cable or USB hub apart from a camera that stopped answering
        return String.format(Locale.US, "%b,%b,%d,%.1f,%b,%d,%s,%s,%.1f,%b,%.2f,%b,%b,%.2f,%.2f",
                new File("/sys/class/net/eth0").exists(), this.camera.isConnected(),
                this.camera.getTimeSinceLastUpdate(), result.getTimestamp(), result.isValid(),
                result.getPipelineIndex(), result.getPipelineType(), tags.toString().trim(),
                Math.toDegrees(this.offCenter), this.shouldSeeTags(pose), this.missingSeconds,
                this.sawTags, this.tipped, this.nearMissingSeconds, this.lowTagSeconds);
    }

    /** Camera setup at init. Waits for the camera, so don't call it while running. */
    public String getSetup() {
        return "pipeline 0 set: " + this.pipelineSet + "; status: " + this.camera.getStatus();
    }

    /** Saves the camera image on the Limelight, without waiting for it. */
    public void saveSnapshot(final String name) {
        if (this.camera.isConnected() && !this.snapshots.isShutdown()) {
            this.snapshots.execute(() -> this.camera.captureSnapshot(name));
        }
    }

    public void close() {
        this.snapshots.shutdown();
    }

    /** Writes the current situation to the robot controller log. */
    public void log(String event, Pose pose, double turretAngle) {
        RobotLog.ii(LOG, "%s | %s | x %.1f y %.1f heading %.0f turret %.0f", event, this.getSummary(),
                pose.x(), pose.y(), Math.toDegrees(pose.heading()), Math.toDegrees(turretAngle));
    }
}
