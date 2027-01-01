package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.GameState;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot;


/**
 * What all autos have in common: making the robot, the setup check before the start, and the end of a run. The steps of an
 * auto, its places and its paths are in its own class.
 */
public abstract class AutoOpMode extends OpMode {
    static final PoseFactory POSES = PoseFactory.degrees(); // Inches from the south west corner, and degrees

    final ElapsedTime autoTimer = new ElapsedTime(); // Time since the start
    final ElapsedTime stateTimer = new ElapsedTime(); // Time since the present state began
    Follower follower;
    Robot robot;
    private SetupWarning setupWarning;
    private IntakeWiggle wiggle; // Null in autos without preloads
    GameState shotState; // Which side was up when the shot started
    private boolean shotAgain = false; // Whether shootAgain() was used since the last volley

    /**
     * Call this first in init(). The turret must face the back of the robot (180 degrees) at that moment.
     * @param color "Red" or "Blue"
     * @param ballCount Balls that must be in the robot at the start. The setup check warns if the sensors see fewer
     * @param expectTags Whether the camera always sees tags from the start. The setup check then warns if it does not
     */
    void createRobot(Pose start, String color, int ballCount, boolean expectTags) {
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        robot = new Robot(hardwareMap, telemetry, follower, color, 180, ballCount, true);
        setupWarning = new SetupWarning(hardwareMap, robot, start, color, ballCount, expectTags);
        if (ballCount > 0) wiggle = new IntakeWiggle(robot);
    }

    /**
     * Checks the setup until the start. If something is wrong, the lights blink red and orange and the gamepads rumble.
     * If only some of the preloads are seen, the intake moves in and out until all are.
     */
    @Override
    public void init_loop() {
        follower.update();
        robot.checkCamera();
        setupWarning.update(gamepad1, gamepad2);
        if (wiggle != null) wiggle.update();
        setupWarning.show(telemetry);
        if (wiggle != null && wiggle.canMove()) telemetry.addLine("INIT NOT FINISHED, the intake may still move");
        telemetry.addData("Tags", robot.getVisibleTags());
        telemetry.update();
    }

    /** Call super.start() first in the start() of an auto. */
    @Override
    public void start() {
        autoTimer.reset();
        if (wiggle != null) wiggle.stop();
    }

    @Override
    public void stop() {
        if (robot == null) return;
        robot.end();
        robot.close();
    }

    /**
     * Starts a volley, and remembers which side is up for isTipped().
     * @param loaded Whether the balls are in place, after a drive with the intake on
     */
    void startVolley(boolean loaded) {
        shotState = robot.getGameState();
        shotAgain = false;
        if (loaded) robot.shootLoaded();
        else robot.shoot();
    }

    /**
     * Call when a volley is over and the hive has not tipped: shoots once more if balls are left, so that the robot does not take
     * them to a flower. Only once per volley, as a ball that is stuck would hold it up.
     * @return Whether it shoots
     */
    boolean shootAgain() {
        if (shotAgain || !robot.hasBalls()) return false;
        shotAgain = true;
        robot.shoot();
        robot.logEvent("SHOOT AGAIN");
        return true;
    }

    /** Whether the hive has tipped since the shot started. */
    boolean isTipped() {
        return robot.getGameState() != shotState;
    }

    boolean isInNorth() {
        return follower.pose().y() > Field.HIVE_Y;
    }

    boolean isInSouth() {
        return follower.pose().y() < Field.HIVE_Y;
    }

    void showTelemetry(Object state) {
        telemetry.addData("State", state);
        telemetry.addData("Game state", robot.getGameState());
        telemetry.addData("Intake", "%s, %d balls", robot.isIntakeOn() ? "ON" : "off", robot.getSeenBalls());
        telemetry.addData("Tags", robot.getVisibleTags());
        telemetry.addData("Sees tip", robot.seesTip());
        telemetry.addData("Aim correction", robot.getAimStatus());
        telemetry.addLine(robot.getClipStatus());
        telemetry.addData("Pose", follower.pose());
        telemetry.update();
    }
}
