package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.BufferedMecanum;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Fires the four preloads from the north wall, then empties the east flower and the south flower, firing after each
 * one at whichever blue target is up. Each side has one shooting spot. Parks in the blue loading zone.
 * Before init, place the robot at NORTH with the intake against the north wall and the turret facing the
 * back of the robot (180 degrees).
 */
@Autonomous(name = "Blue North Auto", group = "Auto")
public class BlueNorthAuto extends OpMode {
    private enum State { DRIVE_TO_SHOOT, SHOOT, CHECK_TIP, DRIVE_TO_FLOWER, COLLECT, PARK }

    private static final double CHECK_SECONDS = 2.5; // The hive needs time to turn over, and a tip shows 1 s after the tags disappear
    private static final double COLLECT_SECONDS = 2.9; // Leaves the flower after this even if not full. Enough for two pushes
    // Rams the flower: the first push also covers the way there, then it backs off and pushes again
    private static final double FIRST_PUSH_SECONDS = 1.6, BACK_SECONDS = 0.55, PUSH_SECONDS = 0.8;
    private static final double RAM_SPEED = 0.75; // Compared to other driving
    // When to drop everything and park, seconds after the start. The way from the north side is longer.
    private static final double PARK_FROM_NORTH = 26, PARK_FROM_SOUTH = 27.5;
    // Leaving the south flower later than this, there is no time to shoot from that side
    private static final double LAST_NORTH_TIME = 20.5, LAST_SOUTH_TIME = 24;

    // Field coordinates in inches and degrees. Every shot from a side is from the same spot and heading,
    // about 45 in from the target: NORTH, which is also the start, or SOUTH.
    private static final PoseFactory POSES = PoseFactory.degrees();
    private static final Pose NORTH = POSES.of(88, 133.5, 90);
    private static final Pose SOUTH = POSES.of(110, 20, -90);
    // In front of each flower, and pushed into it. The robot touches it about 2 in before the pushed pose.
    private static final Pose EAST_FLOWER = POSES.of(118, 96, 0);
    private static final Pose EAST_FLOWER_PUSH = POSES.of(130.5, 96, 0);
    private static final Pose EAST_FLOWER_BACK = POSES.of(124.5, 96, 0);
    private static final Pose SOUTH_FLOWER = POSES.of(96, 22, -90);
    private static final Pose SOUTH_FLOWER_PUSH = POSES.of(96, 13.5, -90);
    private static final Pose SOUTH_FLOWER_BACK = POSES.of(96, 19.5, -90);
    private static final Pose PARK = POSES.of(130, 36, 180);

    // The robot drives forward or backward along each path (tangent or reverseTangent) instead of strafing, which is
    // slower and slips more. Where a path has two parts, it changes between backward and forward.
    private static final Path NORTH_TO_EAST_FLOWER = path(
            line(NORTH, POSES.of(88, 118, 90)).constant(NORTH),
            curve(POSES.of(88, 118, 0), POSES.of(102, 106, 0), POSES.of(106, 97, 0), EAST_FLOWER).tangent()); // Turns first
    private static final Path PUSH_EAST = line(EAST_FLOWER, EAST_FLOWER_PUSH).constant(EAST_FLOWER);
    private static final Path BACK_EAST = line(EAST_FLOWER_PUSH, EAST_FLOWER_BACK).constant(EAST_FLOWER);
    private static final Path RAM_EAST = line(EAST_FLOWER_BACK, EAST_FLOWER_PUSH).constant(EAST_FLOWER);
    // Straight back until the flower arm is clear, before any turning
    private static final Pose EAST_CLEAR = POSES.of(122, 96, 0), SOUTH_CLEAR = POSES.of(96, 22, -90);
    private static final Path EAST_OUT = line(EAST_FLOWER_PUSH, EAST_CLEAR).constant(EAST_FLOWER);
    private static final Path SOUTH_OUT = line(SOUTH_FLOWER_PUSH, SOUTH_CLEAR).constant(SOUTH_FLOWER);
    private static final Pose NORTH_TURN = POSES.of(90, 117, 0); // Turns to face the wall from here on, before NORTH
    private static final Path TO_NORTH = line(NORTH_TURN, NORTH).constant(NORTH);
    private static final Path EAST_FLOWER_TO_NORTH = path(EAST_OUT,
            curve(EAST_CLEAR, POSES.of(106, 96, 0), POSES.of(106, 114, 0), NORTH_TURN).reverseTangent(), TO_NORTH);
    private static final Path EAST_FLOWER_TO_SOUTH = path(EAST_OUT,
            curve(EAST_CLEAR, POSES.of(112, 96, 0), POSES.of(112, 112, 0)).reverseTangent(),
            curve(POSES.of(112, 112, 0), POSES.of(112, 66, 0), POSES.of(110, 60, 0), SOUTH).tangent());
    private static final Path SOUTH_TO_FLOWER = path(
            curve(SOUTH, POSES.of(110, 35, 0), POSES.of(96, 25, 0), POSES.of(96, 40, 0)).reverseTangent(),
            line(POSES.of(96, 40, 0), SOUTH_FLOWER).constant(SOUTH_FLOWER));
    private static final Path NORTH_TO_SOUTH_FLOWER = path(
            line(NORTH, POSES.of(88, 118, 90)).constant(NORTH),
            curve(POSES.of(88, 118, 0), POSES.of(112, 112, 0), POSES.of(114, 80, 0), POSES.of(126, 34, 0),
                    POSES.of(96, 40, 0), SOUTH_FLOWER).tangent()); // Turns first
    private static final Path PUSH_SOUTH = line(SOUTH_FLOWER, SOUTH_FLOWER_PUSH).constant(SOUTH_FLOWER);
    private static final Path BACK_SOUTH = line(SOUTH_FLOWER_PUSH, SOUTH_FLOWER_BACK).constant(SOUTH_FLOWER);
    private static final Path RAM_SOUTH = line(SOUTH_FLOWER_BACK, SOUTH_FLOWER_PUSH).constant(SOUTH_FLOWER);
    // The one sideways drive: 14 in, and 1.4 s faster than driving around to the same spot
    private static final Path SOUTH_FLOWER_TO_SOUTH = path(
            SOUTH_OUT, line(SOUTH_CLEAR, SOUTH).constant(SOUTH));
    private static final Path SOUTH_FLOWER_TO_NORTH = path(SOUTH_OUT,
            curve(SOUTH_CLEAR, POSES.of(96, 38, 0), POSES.of(121, 36, 0), POSES.of(114, 90, 0), POSES.of(112, 112, 0), NORTH_TURN)
                    .reverseTangent(), TO_NORTH);

    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private Follower follower;
    private Robot robot;
    private State state;
    private GameState shotState; // Which target was up when the shot started
    private int volleys = 0;
    private final ElapsedTime ramTimer = new ElapsedTime();
    private double ramSeconds; // How long the current push or back-off takes
    private boolean pushing;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(NORTH);
        robot = new Robot(hardwareMap, telemetry, follower, "Blue", 180, 4, true);
        robot.setGameState(GameState.BLUE_NORTH);
    }

    /** Check this before start: without the camera, a tip can't be detected. */
    @Override
    public void init_loop() {
        follower.update();
        robot.checkCamera();
        telemetry.addData("Camera", robot.isCameraConnected() ? "connected" : "NOT CONNECTED, check its USB cable");
        telemetry.addData("Tags", robot.getVisibleTags()); // The turret faces the hive, so tags should show here
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.reset();
        robot.flowerUp();
        follower.hold(NORTH);
        shoot();
    }

    @Override
    public void loop() {
        robot.update();

        double parkTime = follower.pose().y() > 72 ? PARK_FROM_NORTH : PARK_FROM_SOUTH;
        if (state != State.PARK && autoTimer.seconds() > parkTime) park();

        boolean tipped = robot.getGameState() != shotState;
        switch (state) {
            case DRIVE_TO_SHOOT:
                if (!follower.following()) shoot();
                break;

            case SHOOT:
                if (tipped) {
                    robot.stop(); // Keeps the balls that are left for the other target
                    leaveShootingSpot();
                } else if (!robot.isShooting()) {
                    if (volleys == 2) leaveShootingSpot(); // Parks after the last volley, whether it tipped or not
                    else setState(State.CHECK_TIP);
                }
                break;

            case CHECK_TIP: // Stays, because a tip can only be seen from where the tags were seen
                if (tipped || stateTimer.seconds() > CHECK_SECONDS) leaveShootingSpot();
                break;

            case DRIVE_TO_FLOWER:
                robot.intake(); // Already running when it reaches the flower
                if (!follower.following()) {
                    setSpeed(RAM_SPEED);
                    follower.follow(atEastFlower() ? PUSH_EAST : PUSH_SOUTH);
                    pushing = true;
                    ramTimer.reset();
                    ramSeconds = FIRST_PUSH_SECONDS;
                    setState(State.COLLECT);
                }
                break;

            case COLLECT:
                robot.intake();
                if (robot.isFull() || stateTimer.seconds() > COLLECT_SECONDS) leaveFlower();
                else if (ramTimer.seconds() > ramSeconds) ram();
                break;

            case PARK:
                break;
        }

        telemetry.addData("State", state);
        telemetry.addData("Game state", robot.getGameState());
        telemetry.addData("Intake", "%s, %d balls", robot.isIntakeOn() ? "ON" : "off", robot.getSeenBalls());
        telemetry.addData("Tags", robot.getVisibleTags());
        telemetry.addData("Pose", follower.pose());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (robot == null) return;
        robot.end();
        robot.close();
    }

    private void shoot() {
        shotState = robot.getGameState();
        robot.shoot("Auto");
        setState(State.SHOOT);
    }

    private void leaveShootingSpot() {
        volleys++;
        if (volleys == 3) {
            park();
            return;
        }
        if (atEastFlower()) follower.follow(NORTH_TO_EAST_FLOWER);
        else follower.follow(follower.pose().y() > 72 ? NORTH_TO_SOUTH_FLOWER : SOUTH_TO_FLOWER);
        setState(State.DRIVE_TO_FLOWER);
        robot.flowerDown();
    }

    /** The first flower is the east one, the second the south one. Each holds only four balls. */
    private boolean atEastFlower() {
        return volleys == 1;
    }

    /** Switches between pushing into the flower and backing off, to loosen balls that are stuck. */
    private void ram() {
        pushing = !pushing;
        if (pushing) follower.follow(atEastFlower() ? RAM_EAST : RAM_SOUTH);
        else follower.follow(atEastFlower() ? BACK_EAST : BACK_SOUTH);
        ramSeconds = pushing ? PUSH_SECONDS : BACK_SECONDS;
        ramTimer.reset();
    }

    /** Goes to the side that is up. Spins the wheel up on the way, with the intake still on to settle the balls. */
    private void leaveFlower() {
        boolean north = robot.getGameState() == GameState.BLUE_NORTH;
        setSpeed(1);
        if (!atEastFlower() && autoTimer.seconds() > (north ? LAST_NORTH_TIME : LAST_SOUTH_TIME)) {
            park(); // Keeps the balls for TeleOp
            return;
        }
        robot.flowerUp();
        robot.preShoot();
        if (atEastFlower()) follower.follow(north ? EAST_FLOWER_TO_NORTH : EAST_FLOWER_TO_SOUTH);
        else follower.follow(north ? SOUTH_FLOWER_TO_NORTH : SOUTH_FLOWER_TO_SOUTH);
        setState(State.DRIVE_TO_SHOOT);
    }

    /**
     * Can start from any shooting spot or flower, so the path is made here. Drives forward from the north side and
     * backward from the south side, where the robot faces away from the zone, and from NORTH, where it faces the wall.
     */
    private void park() {
        robot.end(); // Nothing is shot after this, so the turret can turn to the back on the way
        setSpeed(1);
        robot.flowerUp();
        Pose pose = follower.pose();
        boolean north = pose.y() > 72;
        if (north && Math.sin(pose.heading()) > 0.5) {
            follower.follow(curve(pose, POSES.of(pose.x(), pose.y() - 20, 0), POSES.of(PARK.x(), 112, 0), PARK).reverseTangent());
            setState(State.PARK);
            return;
        }
        double reach = Math.hypot(PARK.x() - pose.x(), PARK.y() - pose.y()) / 2;
        double ahead = north ? reach : -reach;
        Pose leave = POSES.of(pose.x() + ahead * Math.cos(pose.heading()), pose.y() + ahead * Math.sin(pose.heading()), 0);
        Pose arrive = north ? POSES.of(PARK.x(), PARK.y() + reach, 0) : POSES.of(PARK.x() - reach, PARK.y(), 0);
        Path toPark = curve(pose, leave, arrive, PARK);
        follower.follow(north ? toPark.tangent() : toPark.reverseTangent());
        setState(State.PARK);
    }

    private void setSpeed(double speed) {
        ((BufferedMecanum) follower.drivetrain).setAutoSpeed(speed);
    }

    private void setState(State newState) {
        state = newState;
        stateTimer.reset();
        robot.logEvent(newState.toString());
    }
}
