package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.field.GameState;
import org.firstinspires.ftc.teamcode.robot.Robot;

/**
 * For a partner that tips the hive from the north. In this order:
 * <ol><li>LINE_UP: drives to the front of the south flower and lowers the flower intake.</li>
 * <li>WAIT_FOR_TIP: waits until the camera sees the tags of the south cell, so until it is up.</li>
 * <li>SHOOT: two seconds later, fires the four preloads.</li>
 * <li>COLLECT: drives into the flower and shoots what it collects.</li>
 * <li>PARK: after PARK_SECONDS, from any step. If the hive never tips, it parks with the preloads.</li></ol>
 * Before init, place the robot at START: the intake against the south wall, its west side on the seam between the third and
 * the fourth tile from the west (the middle of the field), and the turret facing the back of the robot (180 degrees).
 */
@Autonomous(name = "Blue South Auto", group = "Auto")
public class BlueSouthAuto extends AutoOpMode {
    private enum State { LINE_UP, WAIT_FOR_TIP, SHOOT, COLLECT, PARK }

    private static final double TIP_WAIT_SECONDS = 2; // From seeing the south cell up until it shoots
    private static final double PARK_SECONDS = 27.7; // After the start
    private static final double RAM_SPEED = 0.62; // Compared to other driving

    // Field coordinates in inches and degrees. The front faces the south wall (y = 0) all the time.
    private static final Pose START = POSES.of(72 + Robot.SIDE, 10.5, -90); // Its west side is at x = 72
    // The rest is as in BlueNorthAuto. SHOOT_POSE is in front of the flower, with room to lower the flower intake. Keep its y at 36
    // or less, or the camera can't tell whether the hive has tipped.
    private static final Pose SHOOT_POSE = POSES.of(96, 25, -90);
    private static final Pose SOUTH_FLOWER_PUSH = POSES.of(96, 14.5, -90);
    private static final Pose IN_SOUTH_FLOWER = POSES.of(96, 17, -90);
    private static final Pose PARK = POSES.of(130, 28, -90);
    private static final double SOUTH_FLOWER_OUT = 27; // The robot is out of the flower from this y on

    // Backs off the wall first, as the flower is in the way on the straight line
    private static final Path LINE_UP = curve(START, POSES.of(START.x(), SHOOT_POSE.y(), 0), SHOOT_POSE).constant(SHOOT_POSE);
    private static final Path PUSH = line(SHOOT_POSE, SOUTH_FLOWER_PUSH).constant(SHOOT_POSE);

    private final ElapsedTime tipTimer = new ElapsedTime(); // Time since the south cell was first seen up
    private FlowerRam flowerRam;
    private State state;
    private boolean southUp = false; // Whether the camera has seen the south cell up
    private boolean tipSeen = false; // Whether it was ever up

    @Override
    public void init() {
        createRobot(START, "Blue", 4, false); // No tags are visible while the north is up
        flowerRam = new FlowerRam(robot, RAM_SPEED);
        // Not up yet, but the turret and the wheel get ready for it. Only southUp tells whether it is.
        robot.setGameState(GameState.BLUE_SOUTH);
        robot.setSweepAllowed(false); // There are no tags until the tip
        robot.expectTagsAt(SHOOT_POSE);
        robot.expectTagsAt(IN_SOUTH_FLOWER);
    }

    @Override
    public void start() {
        super.start();
        robot.flowerUp();
        robot.preShoot(); // Ready before the tip
        follower.follow(LINE_UP);
        setState(State.LINE_UP);
    }

    @Override
    public void loop() {
        robot.update();
        watchForTip();
        if (state != State.PARK && autoTimer.seconds() > PARK_SECONDS) park();

        switch (state) {
            case LINE_UP: lineUp(); break;
            case WAIT_FOR_TIP: waitForTip(); break;
            case SHOOT: shootPreloads(); break;
            case COLLECT: collect(); break;
            case PARK: break;
        }

        // Marks the real time of a tip in the log, to compare with the detected one. Changes nothing else.
        if (gamepad1.aWasPressed()) robot.logEvent("REAL TIP (button)");
        showTelemetry();
    }

    private void watchForTip() {
        if (robot.seesHiveState()) southUp = robot.getGameState() == GameState.BLUE_SOUTH;
        if (southUp && !tipSeen) {
            tipSeen = true;
            robot.setSweepAllowed(true);
            tipTimer.reset();
            robot.logEvent("SOUTH UP");
        }
    }

    private void lineUp() {
        if (follower.following()) return;
        robot.flowerDown(); // Only here, as it would hit the flower from the side. Stays down until the end
        setState(State.WAIT_FOR_TIP);
    }

    private void waitForTip() {
        if (southUp && tipTimer.seconds() > TIP_WAIT_SECONDS) {
            robot.shoot();
            setState(State.SHOOT);
        }
    }

    /** Always finishes the preloads, as the camera may lose the tags for a moment. Shoots once more if some are left. */
    private void shootPreloads() {
        boolean done = !robot.isShooting() || robot.isShotEmpty();
        if (!done || !robot.isFlowerReady()) return;
        if (robot.isShooting()) robot.stop();
        if (southUp && shootAgain()) return;
        robot.preShoot(); // Ready for the balls from the flower
        flowerRam.start(PUSH, SHOOT_POSE);
        setState(State.COLLECT);
    }

    private void collect() {
        if (southUp && flowerRam.isBackIn()) {
            if (!robot.isShooting()) robot.shootWhileCollecting();
        } else {
            if (robot.isShooting()) robot.stop(); // Tipped back, so the balls would miss
            robot.intake();
        }
        flowerRam.update();
    }

    /** Never turns. Leaves the flower intake as it is. */
    private void park() {
        robot.end(); // Nothing is shot after this, so the turret can turn to the back on the way
        robot.setPathSpeed(1);
        Pose pose = follower.pose();
        boolean inFlower = robot.isFlowerDown() && pose.y() < SOUTH_FLOWER_OUT;
        Path way = inFlower ? curve(pose, POSES.of(96, 34, 0), POSES.of(104, 30, 0), PARK) : line(pose, PARK);
        follower.follow(way.constant(PARK));
        setState(State.PARK);
    }

    private void setState(State newState) {
        state = newState;
        robot.logEvent(newState.toString());
    }

    private void showTelemetry() {
        telemetry.addData("State", state);
        telemetry.addData("South side up", southUp);
        telemetry.addData("Intake", "%s, %d balls", robot.isIntakeOn() ? "ON" : "off", robot.getSeenBalls());
        telemetry.addData("Tags", robot.getVisibleTags());
        telemetry.addData("Aim correction", robot.getAimStatus());
        telemetry.addLine(robot.getClipStatus());
        telemetry.addData("Pose", follower.pose());
        telemetry.update();
    }
}
