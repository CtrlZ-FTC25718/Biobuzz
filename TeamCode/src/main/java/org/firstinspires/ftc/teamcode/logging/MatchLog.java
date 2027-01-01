package org.firstinspires.ftc.teamcode.logging;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.field.GameState;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.shooter.Shooter;
import org.firstinspires.ftc.teamcode.vision.GameStatus;

import java.util.Locale;

/**
 * Records what the robot does in FIRST/data/RunLog-(date).csv on the Control Hub, and saves camera images on the Limelight
 * at each event. Only reads the robot, never changes anything on it.
 */
public class MatchLog {
    private static final double LOG_SECONDS = 0.05;

    private final Robot robot;
    private final RunLog file = new RunLog("RunLog", "event,gameState,x,y,heading,turret,balls,intake,shooting,feeding,wheel,volts," + GameStatus.LOG_HEADER);
    private final ElapsedTime rowTimer = new ElapsedTime(); // Time since the last row

    // As of the last update()
    private String lastTags = "";
    private GameState lastState;

    private int balls;
    private boolean preloaded = true; // Logs the given ball count until the sensors see a ball or a shot ends
    private int snapshotCount = 0;

    /** @param ballCount Balls in the robot at the start */
    public MatchLog(Robot robot, int ballCount) {
        this.robot = robot;
        this.balls = ballCount;
    }

    /** Counts the balls for the log. Call once per loop, after the sensors were read. */
    public void updateBallCount() {
        int seenBalls = robot.intake.getBallCount();
        if (seenBalls > 0 || robot.shooter.isNearShotEnd()) preloaded = false;
        if (!preloaded) balls = seenBalls;
    }

    /** Adds a row regularly, and right away when the tags or the game state change. */
    public void update() {
        String tags = robot.gameStatus.getDetected().toString();
        GameState state = robot.getGameState();
        boolean due = !tags.equals(lastTags) || rowTimer.seconds() > LOG_SECONDS;
        if (state != lastState) recordEvent("state " + lastState + " to " + state);
        else if (due) writeRow("");
        lastTags = tags;
        lastState = state;
    }

    /** Adds a row with this name, and saves what the camera sees at that moment. */
    public void recordEvent(String event) {
        writeRow(event);
        String name = event.replaceAll("[^A-Za-z0-9]+", "_");
        robot.gameStatus.saveSnapshot("run" + (snapshotCount++) + "_" + name.substring(0, Math.min(12, name.length())));
    }

    private void writeRow(String event) {
        rowTimer.reset();
        Pose pose = robot.follower.pose();
        Shooter shooter = robot.shooter;
        file.write(String.format(Locale.US, "%s,%s,%.2f,%.2f,%.1f,%.1f,%d,%b,%b,%b,%.0f,%.2f,%s",
                event.replaceAll("[,\\r\\n]+", ";"), robot.getGameState(), pose.x(), pose.y(), Math.toDegrees(pose.heading()),
                Math.toDegrees(shooter.getState()), balls, robot.isIntakeOn(), robot.isShooting(), shooter.isFeeding(),
                shooter.getShooterVelocity(), shooter.getVoltage(), robot.gameStatus.getLogRow(pose)));
    }

    /** Closes the file. Call once at the end of the run. */
    public void close() {
        file.close();
    }
}
