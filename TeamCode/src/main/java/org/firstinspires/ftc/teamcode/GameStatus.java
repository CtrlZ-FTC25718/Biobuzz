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
    private static final double RED_HIVE_X = 60, BLUE_HIVE_X = 84;
    private static final double MIN_DISTANCE = 42; // Closer than this, tags may be visible in both states
    private static final double TIP_SECONDS = 1.0; // Longer than a ball or robot briefly blocks the view
    private static final double MAX_OFF_CENTER = Math.toRadians(25); // The camera sees 27 degrees to each side
    private static final double SAME_AREA = 4; // Missing tags only count this close to where some were seen

    // Attributes
    private final Limelight3A camera;
    private final GameState southState;
    private final GameState northState;
    private final double hiveX;

    private List<Integer> detectedList = new ArrayList<>();
    private final List<double[]> seenFrom = new ArrayList<>(); // Places that saw tags
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double missingSeconds = 0; // Only counts while the camera should see the tags
    private boolean sawTags = false;
    private boolean tipped = false;
    private double offCenter = Double.NaN; // Angle from the hive to where the camera points
    private final boolean pipelineSet;
    private final ExecutorService snapshots = Executors.newSingleThreadExecutor(); // Slow requests

    public GameStatus(HardwareMap hardwareMap, String color) {

        this.camera = hardwareMap.get(Limelight3A.class, "limelight");
        boolean red = color.equals("Red");
        this.southState = red ? GameState.RED_SOUTH : GameState.BLUE_SOUTH;
        this.northState = red ? GameState.RED_NORTH : GameState.BLUE_NORTH;
        this.hiveX = red ? RED_HIVE_X : BLUE_HIVE_X;

        // Camera Initialization
        this.pipelineSet = this.camera.pipelineSwitch(0);
        this.camera.start();
    }

    private void updateDetected() {

        this.detectedList = new ArrayList<>();

        LLResult result = this.camera.getLatestResult();

        if (!this.camera.isConnected() || result == null || !result.isValid()) {
            return;
        }

        for (LLResultTypes.FiducialResult fr : result.getFiducialResults()) {
            this.detectedList.add(fr.getFiducialId());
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

        double fromHive = pose.y() - HIVE_Y;
        if (!(Math.abs(fromHive) >= MIN_DISTANCE)) { // Also true for an invalid pose
            return null;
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
        if (!this.camera.isConnected() || Math.abs(this.offCenter) > MAX_OFF_CENTER || !this.isNearSeen(pose, SAME_AREA)) {
            return null;
        }

        this.missingSeconds += dt;
        if (this.missingSeconds <= TIP_SECONDS) return null;
        if (!this.tipped) this.log("no tags for " + TIP_SECONDS + " s: " + farState, pose, turretAngle);
        this.tipped = true;
        return farState;
    }

    private boolean isNearSeen(Pose pose, double distance) {
        for (double[] seen : this.seenFrom) {
            if (Math.hypot(pose.x() - seen[0], pose.y() - seen[1]) <= distance) return true;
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
            + "tags(id:tx:ty:area),offCenterDeg,nearSeen,missingSeconds,sawTags,tipped";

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
        return String.format(Locale.US, "%b,%b,%d,%.1f,%b,%d,%s,%s,%.1f,%b,%.2f,%b,%b",
                new File("/sys/class/net/eth0").exists(), this.camera.isConnected(),
                this.camera.getTimeSinceLastUpdate(), result.getTimestamp(), result.isValid(),
                result.getPipelineIndex(), result.getPipelineType(), tags.toString().trim(),
                Math.toDegrees(this.offCenter), this.isNearSeen(pose, SAME_AREA), this.missingSeconds,
                this.sawTags, this.tipped);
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
