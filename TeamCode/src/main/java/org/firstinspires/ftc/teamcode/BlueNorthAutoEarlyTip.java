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
 * The same as BlueNorthAuto, but the camera also watches for the first tip on the way to the east flower and in it. If it
 * saw one, the robot goes straight from there to the south side, east of the hive, instead of coming back north to check.
 * Fires the four preloads from the north wall and goes straight to the east flower. If it saw no tip until it leaves
 * there, it comes back north and shoots, or goes south from there if the hive has tipped by then. It then goes south
 * under the hive, between its two sides (x = 48 and x = 96). On the south side it shoots in front of the flower, then drives
 * into it and shoots what it collects, until it is time to park. If the hive tips back to the north before
 * that third volley, it collects instead and shoots from the north. After that it stays and only collects. The flower intake stays down from the first flower on. Without balls it skips the shot and goes on to the next flower. Parks in the blue
 * loading zone.
 * Before init, place the robot at NORTH with the intake against the north wall and the turret facing the
 * back of the robot (180 degrees).
 */
@Autonomous(name = "Blue North Auto Early Tip", group = "Auto")
public class BlueNorthAutoEarlyTip extends OpMode {
    private enum State { DRIVE_TO_SHOOT, SHOOT, CHECK_TIP, DRIVE_TO_FLOWER, COLLECT, CHECK_NORTH, PARK }

    private static final double CHECK_SECONDS = 2.5; // After the second volley. The hive needs time to turn over, and a tip shows 0.8 s after the tags disappear
    private static final double CHECK_NORTH_SECONDS = 1.3; // Back in the north. Only waits this long if the camera can't tell, and then shoots
    // Leaves the flower after this even if not full. The first is enough for both rams, the second only for one, as it would be too
    // late to shoot in the north otherwise. While the south is up it stays in the second one until it is time to park.
    private static final double FIRST_COLLECT_SECONDS = 4.3, SECOND_COLLECT_SECONDS = 2.4;
    // At a flower: rams it once, waits, backs far out, then drives most of the way back in and stays. It shoots only from then on.
    private static final double DRIVE_IN_SECONDS = 0.65, WAIT_SECONDS = 1.5;
    private static final double BACK_SECONDS = 1.2; // At most, usually it is there earlier
    private static final double BACK_INCHES = 8; // From where the flower stopped the robot
    private static final double RETURN_INCHES = 5; // Forward again. Less than BACK_INCHES, so that it does not go fully in
    private static final double BACK_SPEED = 0.6; // Compared to other driving
    private static final double RAM_SPEED = 0.62; // Compared to other driving
    // When to drop everything and park, seconds after the start. The way from the north side is longer.
    private static final double PARK_FROM_NORTH = 26, PARK_FROM_SOUTH = 27.7;
    private static final double PARK_INSTEAD_OF_UNDER = 24; // It can't park until it is out on the other side

    // The flower intake reaches 19 in from the odometry center when down. Lowered only below this y, off the north wall.
    private static final double FLOWER_DOWN_FROM = 124;
    private static final double EAST_FLOWER_OUT = 119, SOUTH_FLOWER_OUT = 27; // It is out of the flower from this x or y on
    private static final double FLOWER_DOWN_SECONDS = 0.5; // Until it is really down
    private static final double UNDER_TO = 40; // Below this y the robot is out from under the hive

    // Field coordinates in inches and degrees. NORTH is also the start. NORTH_NEAR is one tile closer to the hive, facing
    // the east flower, so that the robot does not turn on the way back from it. SOUTH is right in front of the south
    // flower, with room to lower the flower intake. They are 46, 22 and 33 in from the target.
    private static final PoseFactory POSES = PoseFactory.degrees();
    private static final Pose NORTH = POSES.of(88, 133.5, 90);
    private static final Pose NORTH_NEAR = POSES.of(88, 125, 0);
    private static final Pose SOUTH = POSES.of(96, 25, -90);
    // In front of each flower, and pushed into it. The flower stops the robot at about x = 127 or
    // y = 18 with the flower intake down.
    private static final Pose EAST_FLOWER = POSES.of(118, 96, 0);
    private static final Pose EAST_FLOWER_PUSH = POSES.of(127.5, 96, 0);
    private static final Pose SOUTH_FLOWER_PUSH = POSES.of(96, 14.5, -90);
    private static final Pose IN_SOUTH_FLOWER = POSES.of(96, 17, -90); // In the middle of the pushes
    // In the south part of the loading zone, which is about y = 24 to 48. Faces south, as the flower intake would hit the east wall
    private static final Pose PARK = POSES.of(130, 28, -90);
    // On the way there from the north it turns between these, beside the hive
    private static final Pose PARK_TURN = POSES.of(113, 94, 0), PARK_TURNED = POSES.of(118, 60, -90);

    // The robot drives forward or backward along each path (tangent or reverseTangent) instead of strafing, which is
    // slower and slips more, except to and from NORTH_NEAR and to line up with the south flower. Where a path has two parts, it changes between backward and forward.
    private static final Path NORTH_TO_EAST_FLOWER = path(
            line(NORTH, POSES.of(88, 118, 90)).constant(NORTH),
            curve(POSES.of(88, 118, 0), POSES.of(102, 106, 0), POSES.of(106, 97, 0), EAST_FLOWER).tangent()); // Turns first
    private static final Path PUSH_EAST = line(EAST_FLOWER, EAST_FLOWER_PUSH).constant(EAST_FLOWER);
    // Straight back until the flower intake is out, before any turning
    private static final Pose EAST_CLEAR = POSES.of(115, 96, 0), SOUTH_CLEAR = POSES.of(96, 29, -90);
    private static final Pose BESIDE_HIVE = POSES.of(115, 62, -90);
    private static final Path EAST_OUT = line(EAST_FLOWER_PUSH, EAST_CLEAR).constant(EAST_FLOWER);
    private static final Path SOUTH_OUT = line(SOUTH_FLOWER_PUSH, SOUTH_CLEAR).constant(SOUTH);
    private static final Path EAST_FLOWER_TO_NORTH_NEAR = path(EAST_OUT,
            curve(EAST_CLEAR, POSES.of(106, 109.5, 0), NORTH_NEAR).constant(NORTH_NEAR)); // Never turns
    private static final Path EAST_FLOWER_TO_SOUTH = path(EAST_OUT,
            line(EAST_CLEAR, BESIDE_HIVE).linear(Math.toRadians(0), Math.toRadians(-90)), // Turns once, between the hive and the wall
            curve(BESIDE_HIVE, POSES.of(115, 34, 0), POSES.of(98, 34, 0), SOUTH).constant(SOUTH)); // Then sideways to the flower
    private static final Path PUSH_SOUTH = line(SOUTH, SOUTH_FLOWER_PUSH).constant(SOUTH);
    // Under the hive, 8 in from its east side, which is the shortest way. Turns before it, far enough north that the lowered
    // flower intake stays clear of that side.
    private static final Pose UNDER_START = POSES.of(80, 114, -90), UNDER_END = POSES.of(80, 52, -90);
    private static final Path NORTH_NEAR_TO_SOUTH = path(
            line(NORTH_NEAR, UNDER_START).linear(Math.toRadians(0), Math.toRadians(-90)),
            line(UNDER_START, UNDER_END).constant(UNDER_END),
            curve(UNDER_END, POSES.of(80, 34, 0), POSES.of(96, 38, 0), SOUTH).constant(SOUTH)); // Sideways to the flower, without turning
    // Not to NORTH, as the lowered flower intake would hit the wall there
    private static final Path SOUTH_FLOWER_TO_NORTH_NEAR = path(SOUTH_OUT,
            curve(SOUTH_CLEAR, POSES.of(96, 38, 0), POSES.of(123, 34, 0), POSES.of(116, 90, 0), POSES.of(114, 109.5, 0), NORTH_NEAR)
                    .reverseTangent());

    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private Follower follower;
    private Robot robot;
    private State state;
    private GameState shotState; // Which target was up when the shot started
    private int volleys = 0;
    private final ElapsedTime ramTimer = new ElapsedTime();
    private int rams; // How often it has driven into this flower
    private Pose stopped; // Where the flower stopped the robot
    private boolean thirdVolley = false; // Whether it started to shoot from inside the south flower
    private boolean pushing;
    private boolean flowerDown; // From the first flower on
    private final ElapsedTime flowerTimer = new ElapsedTime(); // Time since lowering it
    private boolean goingUnder; // On the way south under the hive, until it is out again

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(NORTH);
        robot = new Robot(hardwareMap, telemetry, follower, "Blue", 180, 4, true);
        robot.setGameState(GameState.BLUE_NORTH);
        robot.setVelocityByDistance(true); // It shoots from four different distances
        robot.expectTagsAt(NORTH_NEAR);
        robot.expectTagsAt(IN_SOUTH_FLOWER);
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

        double y = follower.pose().y();
        if (goingUnder && y < UNDER_TO) {
            goingUnder = false;
            robot.setTracking(true);
        }
        // Never turns to the parking zone under the hive, as its side is in the way. Drives out to the south first,
        // which is also as fast as going around from anywhere on this way.
        double parkTime = y > 72 ? PARK_FROM_NORTH : PARK_FROM_SOUTH;
        if (state != State.PARK && !goingUnder && autoTimer.seconds() > parkTime) park();

        boolean tipped = robot.getGameState() != shotState;
        switch (state) {
            case DRIVE_TO_SHOOT:
                if (follower.following()) break;
                if (atEastFlower() && follower.pose().y() > 72) setState(State.CHECK_NORTH);
                else shootIfLoaded();
                break;

            case CHECK_NORTH: // Whether the first volley tipped the hive
                if (robot.seesTip()) robot.setGameState(GameState.BLUE_SOUTH);
                if (robot.getGameState() == GameState.BLUE_SOUTH && robot.getSeenBalls() > 0) {
                    goUnder(State.DRIVE_TO_SHOOT);
                } else if (robot.seesHiveState() || stateTimer.seconds() > CHECK_NORTH_SECONDS) {
                    shootIfLoaded();
                }
                break;

            case SHOOT:
                if (y < 72) { // Stands still until the shot is over, then drives into the flower
                    lowerFlower();
                    if (tipped) robot.stop(); // Keeps the balls that are left for the other target
                    if ((!robot.isShooting() || robot.isShotEmpty()) && isFlowerIntakeDown()) {
                        if (robot.isShooting()) robot.stop();
                        if (robot.getGameState() == GameState.BLUE_SOUTH) robot.preShoot(); // Ready for the second ram
                        volleys++;
                        startCollecting();
                    }
                } else if (tipped) {
                    robot.stop(); // Keeps the balls that are left for the other target
                    leaveShootingSpot();
                } else if (!robot.isShooting()) {
                    if (volleys == 1) setState(State.CHECK_TIP);
                    else leaveShootingSpot(); // The first volley is checked later, and nothing follows the last one
                }
                break;

            case CHECK_TIP: // Stays, because a tip can only be seen from where the tags were seen
                if (tipped || stateTimer.seconds() > CHECK_SECONDS) leaveShootingSpot();
                break;

            case DRIVE_TO_FLOWER:
                robot.intake(); // Already running when it reaches the flower
                if (y < FLOWER_DOWN_FROM && !goingUnder) lowerFlower();
                if (!follower.following() && isFlowerIntakeDown()) startCollecting();
                break;

            case COLLECT:
                if (!atEastFlower() && robot.getGameState() == GameState.BLUE_SOUTH) {
                    // The third volley: shoots from inside the flower what it collects, until it is time to park
                    if (rams < 2) {
                        robot.intake();
                    } else if (!robot.isShooting()) {
                        robot.shootWhileCollecting();
                        thirdVolley = true;
                    }
                } else {
                    if (robot.isShooting()) robot.stop(); // Tipped, so the balls would miss
                    robot.intake();
                    // After a tip during the third volley it stays here and collects until it is time to park
                    if (!thirdVolley && (robot.isFull()
                            || stateTimer.seconds() > (atEastFlower() ? FIRST_COLLECT_SECONDS : SECOND_COLLECT_SECONDS))) {
                        leaveFlower();
                        break;
                    }
                }
                if (pushing ? rams < 2 && ramTimer.seconds() > DRIVE_IN_SECONDS + WAIT_SECONDS
                        : !follower.following() || ramTimer.seconds() > BACK_SECONDS) ram();
                break;

            case PARK:
                break;
        }

        telemetry.addData("State", state);
        telemetry.addData("Game state", robot.getGameState());
        telemetry.addData("Intake", "%s, %d balls", robot.isIntakeOn() ? "ON" : "off", robot.getSeenBalls());
        telemetry.addData("Tags", robot.getVisibleTags());
        telemetry.addData("Sees tip", robot.seesTip());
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
        if (follower.pose().y() < 72) {
            robot.shootLoaded();
            robot.preShoot(); // Keeps the wheel running after the shot, for the next balls
        } else {
            robot.shoot("Auto");
        }
        setState(State.SHOOT);
    }

    private void shootIfLoaded() {
        if (robot.getSeenBalls() > 0) {
            shoot();
        } else {
            robot.stopPreShoot();
            leaveShootingSpot();
        }
    }

    private void leaveShootingSpot() {
        volleys++;
        if (volleys == 3) {
            park();
            return;
        }
        if (!atEastFlower() && follower.pose().y() > 72) {
            goUnder(State.DRIVE_TO_FLOWER);
            return;
        }
        if (atEastFlower()) follower.follow(NORTH_TO_EAST_FLOWER); // SOUTH is already in front of its flower
        setState(State.DRIVE_TO_FLOWER);
    }

    /** Goes from NORTH_NEAR to SOUTH. Holds the turret on the way, which would have to turn all around to follow a target right above it. */
    private void goUnder(State next) {
        if (autoTimer.seconds() > PARK_INSTEAD_OF_UNDER) {
            park();
            return;
        }
        goingUnder = true;
        robot.setTracking(false);
        follower.follow(NORTH_NEAR_TO_SOUTH);
        if (robot.getGameState() == GameState.BLUE_SOUTH) robot.preShoot(); // Ready when the first ball comes in
        setState(next);
    }

    /** The first flower is the east one, the second the south one. Each holds only four balls. */
    private boolean atEastFlower() {
        return volleys == 1;
    }

    /** Backs out of the flower after the ram, and then goes back in, but not fully. */
    private void ram() {
        pushing = !pushing;
        if (pushing) rams++;
        setSpeed(pushing ? RAM_SPEED : BACK_SPEED);
        if (!pushing) stopped = follower.pose();
        double out = pushing ? BACK_INCHES - RETURN_INCHES : BACK_INCHES; // From where the flower stopped it
        Pose target = atEastFlower() ? new Pose(stopped.x() - out, EAST_FLOWER.y(), EAST_FLOWER.heading())
                : new Pose(SOUTH.x(), stopped.y() + out, SOUTH.heading());
        follower.follow(line(follower.pose(), target).constant(target));
        ramTimer.reset();
    }

    /** It then stays down until the end. */
    private void lowerFlower() {
        if (flowerDown) return;
        flowerDown = true;
        flowerTimer.reset();
        robot.flowerDown();
    }

    private boolean isFlowerIntakeDown() {
        return flowerDown && flowerTimer.seconds() > FLOWER_DOWN_SECONDS;
    }

    /** Whether the robot can turn or move sideways without catching the lowered flower intake on a flower. */
    private static boolean isOutOfFlower(Pose pose) {
        return pose.y() > 72 ? pose.x() < EAST_FLOWER_OUT : pose.y() > SOUTH_FLOWER_OUT;
    }

    /** Starts with a push into the flower. */
    private void startCollecting() {
        setSpeed(RAM_SPEED);
        follower.follow(atEastFlower() ? PUSH_EAST : PUSH_SOUTH);
        rams = 1;
        pushing = true;
        ramTimer.reset();
        setState(State.COLLECT);
    }

    /** Goes to the side that is up. Spins the wheel up on the way, and takes in no more balls. */
    private void leaveFlower() {
        // Only decided here, so that the turret keeps the camera on the tags until then, and tags that show up again count
        if (atEastFlower() && robot.seesTip()) robot.setGameState(GameState.BLUE_SOUTH);
        boolean north = robot.getGameState() == GameState.BLUE_NORTH;
        setSpeed(1);
        robot.preShoot();
        if (atEastFlower()) follower.follow(north ? EAST_FLOWER_TO_NORTH_NEAR : EAST_FLOWER_TO_SOUTH);
//        else follower.follow(SOUTH_FLOWER_TO_NORTH_NEAR);
        setState(State.DRIVE_TO_SHOOT);
    }

    /** Can start from any shooting spot or flower, or on the way between them, so the path is made here. Leaves the flower intake down. */
    private void park() {
        robot.end(); // Nothing is shot after this, so the turret can turn to the back on the way
        setSpeed(1);
        Pose pose = follower.pose();
        Path out = null; // Straight back out of a flower first
        if (flowerDown && pose.y() < 72 && !isOutOfFlower(pose)) { // Curves out of the south flower without stopping
            follower.follow(curve(pose, POSES.of(96, 34, 0), POSES.of(104, 30, 0), PARK).constant(PARK));
            setState(State.PARK);
            return;
        }
        if (flowerDown && !isOutOfFlower(pose)) {
            Pose clear = EAST_CLEAR;
            out = line(pose, clear).constant(clear);
            pose = clear;
        }
        Path toPark = getParkPath(pose);
        follower.follow(out == null ? toPark : path(out, toPark));
        setState(State.PARK);
    }

    /** Turns only beside or south of the hive, so that the lowered flower intake stays clear of the hive and the walls. */
    private static Path getParkPath(Pose pose) {
        double heading = pose.heading();
        double south = heading + Math.IEEEremainder(PARK.heading() - heading, 2 * Math.PI); // The short way around
        if (pose.y() < 90) return line(pose, PARK).linear(heading, south);
        if (pose.x() < 105 && Math.cos(heading) > 0.7) { // From NORTH_NEAR: around the hive, driving forward all the way
            return curve(pose, POSES.of(116, pose.y(), 0), POSES.of(116, 85, 0), POSES.of(116, 50, 0), POSES.of(130, 52, 0), PARK).tangent();
        }
        return path(line(pose, PARK_TURN).constant(pose),
                line(PARK_TURN, PARK_TURNED).linear(heading, south),
                curve(PARK_TURNED, POSES.of(119, 42, 0), PARK).constant(PARK));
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
