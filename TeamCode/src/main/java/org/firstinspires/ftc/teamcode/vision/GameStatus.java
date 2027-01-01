package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.GameState;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * Tells which side of the hive is up, from the AprilTags that the camera on the turret sees.
 * Both tag clusters of a hive face the side of its raised cell. From far enough away, seeing any of them means that the cell
 * on the robot's side is up. After a tip they all turn away, so a tip shows as the tags disappearing while the camera still
 * points at the hive. There are two answers: update() is certain, seesTip() is earlier (see {@link EarlyTipDetector}).
 *
 * @author Ctrl+Z
 * @version 3.0
 */
public class GameStatus {
    private static final double MIN_DISTANCE = 36; // Inches. Closer to Field.HIVE_Y than this, tags may be visible in both states
    private static final double TIP_SECONDS = 0.8; // Longer than a ball or robot briefly blocks the view
    private static final double MAX_OFF_CENTER = Math.toRadians(25); // The camera sees 27 degrees to each side
    private static final double SAME_AREA = 4; // Missing tags only count this close to where some were seen

    private final Limelight3A camera;
    private final boolean pipelineSet;
    private final ExecutorService snapshots = Executors.newSingleThreadExecutor(); // Slow requests
    private final double hiveX;
    private final GameState southState, northState;
    private final EarlyTipDetector earlyTip;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private List<LLResultTypes.FiducialResult> tags = new ArrayList<>(); // In the latest camera result
    private List<Integer> detected = new ArrayList<>(); // Their IDs
    private double frameTime = Double.NaN; // Of that result
    private double offCenter = Double.NaN; // Angle from the hive to where the camera points
    private boolean sawTags = false; // In this run

    private final List<Pose> seenFrom = new ArrayList<>(); // Places that saw tags
    private final List<Pose> expectedFrom = new ArrayList<>(); // Other places that should see tags, see expectTagsAt()
    private double missingSeconds = 0; // Only counts while the camera should see the tags
    private boolean missingInSouth = false; // On which side of the hive that is
    private boolean tipped = false;

    /** @param color "Red", or anything else for blue */
    public GameStatus(HardwareMap hardwareMap, String color) {
        boolean isRed = color.equals("Red");
        hiveX = Field.getHiveX(isRed);
        southState = isRed ? GameState.RED_SOUTH : GameState.BLUE_SOUTH;
        northState = isRed ? GameState.RED_NORTH : GameState.BLUE_NORTH;

        camera = hardwareMap.get(Limelight3A.class, "limelight");
        earlyTip = new EarlyTipDetector(camera, isRed, hiveX);
        pipelineSet = camera.pipelineSwitch(0);
        camera.start();
    }

    // ---- Once per loop

    /**
     * @param pose Robot pose, in inches and radians
     * @param turretAngle Relative to the robot, in radians
     * @return The current state, or null if it can't be told right now
     */
    public GameState update(Pose pose, double turretAngle) {
        double dt = Math.min(loopTimer.seconds(), 0.25);
        loopTimer.reset();
        readCamera();
        double hiveBearing = Math.atan2(Field.HIVE_Y - pose.y(), hiveX - pose.x());
        offCenter = Field.wrap(pose.heading() + turretAngle - hiveBearing);

        if (earlyTip.isAtFirstFlower(pose)) {
            earlyTip.watchLowTags(tags, pose, dt);
        } else {
            GameState nearState = pose.y() < Field.HIVE_Y ? southState : northState;
            earlyTip.watchMissingTags(nearState.isState(detected), pose, turretAngle, dt);
        }

        boolean farEnough = Math.abs(pose.y() - Field.HIVE_Y) >= MIN_DISTANCE; // False for an invalid pose
        return farEnough ? getState(pose, turretAngle, dt) : null;
    }

    /** Only reads the tags, for while the position of the robot is not known. update() also does this. */
    public void readCamera() {
        tags = new ArrayList<>();
        detected = new ArrayList<>();
        LLResult result = camera.getLatestResult();
        if (!camera.isConnected() || result == null || !result.isValid()) return;

        frameTime = result.getTimestamp();
        tags = result.getFiducialResults();
        for (LLResultTypes.FiducialResult tag : tags) detected.add(tag.getFiducialId());
    }

    private GameState getState(Pose pose, double turretAngle, double dt) {
        boolean inSouth = pose.y() < Field.HIVE_Y;
        GameState nearState = inSouth ? southState : northState;
        GameState farState = inSouth ? northState : southState;
        if (inSouth != missingInSouth) { // Tags that were missing on the other side tell nothing about this one
            missingInSouth = inSouth;
            missingSeconds = 0;
        }

        if (southState.isState(detected) || northState.isState(detected)) {
            rememberTags(pose, turretAngle);
            return nearState;
        }

        // Pauses rather than restarts the count while the camera can't tell, or it would never finish
        boolean canTell = camera.isConnected() && !(Math.abs(offCenter) > MAX_OFF_CENTER) && shouldSeeTags(pose);
        if (!canTell) return null;
        missingSeconds += dt;
        if (missingSeconds <= TIP_SECONDS) return null;
        if (!tipped) log("no tags for " + TIP_SECONDS + " s: " + farState, pose, turretAngle);
        tipped = true;
        return farState;
    }

    private void rememberTags(Pose pose, double turretAngle) {
        if (!sawTags || missingSeconds > 0.5) log("sees tags " + detected, pose, turretAngle);
        sawTags = true;
        tipped = false;
        missingSeconds = 0;
        if (!isNear(seenFrom, pose, SAME_AREA / 4)) seenFrom.add(pose);
    }

    private boolean shouldSeeTags(Pose pose) {
        return isNear(seenFrom, pose, SAME_AREA) || sawTags && isNear(expectedFrom, pose, SAME_AREA);
    }

    private static boolean isNear(List<Pose> places, Pose pose, double distance) {
        for (Pose place : places) {
            if (Field.getDistance(pose, place) <= distance) return true;
        }
        return false;
    }

    /**
     * Whether the cell on the side of the robot seems to have gone down, also while driving and near the hive. Faster but
     * less certain than update(), and does not change what that returns. Goes back to false when the tags show up again.
     */
    public boolean seesTip() {
        return sawTags && earlyTip.seesTip();
    }

    // ---- Settings and questions

    /**
     * A place from where tags are visible while the cell on that side is up. Missing tags there then mean that the
     * other side is up, even if the robot was never there before, but only if it saw tags somewhere in this run.
     */
    public void expectTagsAt(Pose pose) {
        expectedFrom.add(pose);
    }

    /** Whether the camera answers. */
    public boolean isConnected() {
        return camera.isConnected();
    }

    /** All tag IDs in the latest camera result. */
    public List<Integer> getDetected() {
        return detected;
    }

    /** The tags in the latest camera result, and the time of that result, which is different for each picture. */
    public List<LLResultTypes.FiducialResult> getTags() {
        return tags;
    }

    /** Time of the latest camera result, which is different for each picture. */
    public double getFrameTime() {
        return frameTime;
    }

    /** For telemetry: what the camera sees, or why it sees nothing. */
    public String getSummary() {
        if (!camera.isConnected()) return "CAMERA NOT CONNECTED";
        if (!sawTags) return "NONE SEEN YET, can't detect a tip. Pipeline type: " + camera.getLatestResult().getPipelineType();
        return String.format("%s, missing for %.1f s", detected, missingSeconds);
    }

    /** Camera setup at init. Waits for the camera, so don't call it while running. */
    public String getSetup() {
        return "pipeline 0 set: " + pipelineSet + "; status: " + camera.getStatus();
    }

    // ---- Logs

    /** Column names for getLogRow(). */
    public static final String LOG_HEADER = "usbLink,connected,sinceUpdateMs,frameTime,valid,pipeline,type,"
            + "tags(id:tx:ty:area),offCenterDeg,nearSeen,missingSeconds,sawTags,tipped,nearMissingSeconds,lowTagSeconds";

    /** Everything the tip detection is based on, so a wrong decision can be traced afterwards. */
    public String getLogRow(Pose pose) {
        LLResult result = camera.getLatestResult();
        StringBuilder tags = new StringBuilder();
        if (result.isValid()) {
            for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                tags.append(String.format(Locale.US, "%d:%.1f:%.1f:%.4f ", tag.getFiducialId(),
                        tag.getTargetXDegrees(), tag.getTargetYDegrees(), tag.getTargetArea()));
            }
        }
        boolean usbLink = new File("/sys/class/net/eth0").exists(); // Tells a lost cable apart from a camera that stopped answering
        return String.format(Locale.US, "%b,%b,%d,%.1f,%b,%d,%s,%s,%.1f,%b,%.2f,%b,%b,%.2f,%.2f",
                usbLink, camera.isConnected(), camera.getTimeSinceLastUpdate(), result.getTimestamp(), result.isValid(),
                result.getPipelineIndex(), result.getPipelineType(), tags.toString().trim(),
                Math.toDegrees(offCenter), shouldSeeTags(pose), missingSeconds,
                sawTags, tipped, earlyTip.getMissingSeconds(), earlyTip.getLowSeconds());
    }

    /** Saves the camera image on the Limelight, without waiting for it. */
    public void saveSnapshot(String name) {
        if (camera.isConnected() && !snapshots.isShutdown()) snapshots.execute(() -> camera.captureSnapshot(name));
    }

    /** Ends the background task that saves pictures. */
    public void close() {
        snapshots.shutdown();
    }

    /** Writes the current situation to the robot controller log. Search for "GameStatus" there. */
    private void log(String event, Pose pose, double turretAngle) {
        RobotLog.ii("GameStatus", "%s | %s | x %.1f y %.1f heading %.0f turret %.0f", event, getSummary(),
                pose.x(), pose.y(), Math.toDegrees(pose.heading()), Math.toDegrees(turretAngle));
    }
}
