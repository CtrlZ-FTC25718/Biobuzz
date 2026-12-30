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
 * BlueNorthAutoEarlyTip for the red alliance, starting in the south. The field is the same after half a turn, so every
 * position here is that one turned around the middle of the field: x and y are 144 minus the blue ones, and headings are
 * 180 degrees more. Everything else must stay the same as there, so make changes in both.
 * Fires the four preloads from the south wall and goes straight to the west flower. The camera watches for the first tip on
 * the way there and in it. If it saw one, the robot goes straight from there to the north side, west of the hive. If not,
 * it comes back south and shoots, or goes north from there if the hive has tipped by then, under the hive, between its two
 * sides (x = 48 and x = 96). On the north side it shoots in front of the flower, then drives into it and shoots what it
 * collects, until it is time to park. If the hive tips back to the south before that third volley, it collects instead and
 * shoots from the south. After that it stays and only collects. The flower intake stays down from the first flower on.
 * Without balls it skips the shot and goes on to the next flower. Parks in the red loading zone.
 * Before init, place the robot at SOUTH with the intake against the south wall and the turret facing the
 * back of the robot (180 degrees).
 */
@Autonomous(name = "Red South Auto Early Tip", group = "Auto")
public class RedSouthAutoEarlyTip extends OpMode {
    private enum State { DRIVE_TO_SHOOT, SHOOT, CHECK_TIP, DRIVE_TO_FLOWER, COLLECT, CHECK_SOUTH, PARK }

    private static final double CHECK_SECONDS = 2.5; // After the second volley. The hive needs time to turn over, and a tip shows 0.8 s after the tags disappear
    private static final double CHECK_SOUTH_SECONDS = 1.3; // Back in the south. Only waits this long if the camera can't tell, and then shoots
    // Leaves the flower after this even if not full. The first is enough for both rams, the second only for one, as it would be too
    // late to shoot in the south otherwise. While the north is up it stays in the second one until it is time to park.
    private static final double FIRST_COLLECT_SECONDS = 4.3, SECOND_COLLECT_SECONDS = 2.4;
    // At a flower: rams it once, waits, backs far out, then drives most of the way back in and stays. It shoots only from then on.
    private static final double DRIVE_IN_SECONDS = 0.65, WAIT_SECONDS = 1.5;
    private static final double BACK_SECONDS = 1.2; // At most, usually it is there earlier
    private static final double BACK_INCHES = 8; // From where the flower stopped the robot
    private static final double RETURN_INCHES = 5; // Forward again. Less than BACK_INCHES, so that it does not go fully in
    private static final double BACK_SPEED = 0.6; // Compared to other driving
    private static final double RAM_SPEED = 0.8; // Compared to other driving
    // When to drop everything and park, seconds after the start. The way from the south side is longer.
    private static final double PARK_FROM_SOUTH = 26, PARK_FROM_NORTH = 27.7;
    private static final double PARK_INSTEAD_OF_UNDER = 24; // It can't park until it is out on the other side

    // The flower intake reaches 19 in from the odometry center when down. Lowered only above this y, off the south wall.
    private static final double FLOWER_DOWN_FROM = 20;
    private static final double WEST_FLOWER_OUT = 25, NORTH_FLOWER_OUT = 117; // It is out of the flower from this x or y on
    private static final double FLOWER_DOWN_SECONDS = 0.5; // Until it is really down
    private static final double UNDER_TO = 104; // Above this y the robot is out from under the hive

    // Field coordinates in inches and degrees. SOUTH is also the start. SOUTH_NEAR is one tile closer to the hive, facing
    // the west flower, so that the robot does not turn on the way back from it. NORTH is right in front of the north
    // flower, with room to lower the flower intake. They are 46, 22 and 33 in from the target.
    private static final PoseFactory POSES = PoseFactory.degrees();
    private static final Pose SOUTH = POSES.of(56, 10.5, -90);
    private static final Pose SOUTH_NEAR = POSES.of(56, 19, 180);
    private static final Pose NORTH = POSES.of(48, 119, 90);
    // In front of each flower, and pushed into it. The flower stops the robot at about x = 17 or
    // y = 126 with the flower intake down.
    private static final Pose WEST_FLOWER = POSES.of(26, 48, 180);
    private static final Pose WEST_FLOWER_PUSH = POSES.of(13.5, 48, 180);
    private static final Pose NORTH_FLOWER_PUSH = POSES.of(48, 131.5, 90); // 2 in deeper than on blue
    private static final Pose IN_NORTH_FLOWER = POSES.of(48, 127, 90); // In the middle of the pushes
    // In the north part of the loading zone, which is about y = 96 to 120. Faces north, as the flower intake would hit the west wall
    private static final Pose PARK = POSES.of(14, 116, 90);
    // On the way there from the south it turns between these, beside the hive
    private static final Pose PARK_TURN = POSES.of(31, 50, 180), PARK_TURNED = POSES.of(26, 84, 90);

    // The robot drives forward or backward along each path (tangent or reverseTangent) instead of strafing, which is
    // slower and slips more, except to and from SOUTH_NEAR and to line up with the north flower. Where a path has two parts, it changes between backward and forward.
    private static final Path SOUTH_TO_WEST_FLOWER = path(
            line(SOUTH, POSES.of(56, 26, -90)).constant(SOUTH),
            curve(POSES.of(56, 26, 180), POSES.of(42, 38, 180), POSES.of(38, 47, 180), WEST_FLOWER).tangent()); // Turns first
    private static final Path PUSH_WEST = line(WEST_FLOWER, WEST_FLOWER_PUSH).constant(WEST_FLOWER);
    // Straight back until the flower intake is out, before any turning
    private static final Pose WEST_CLEAR = POSES.of(29, 48, 180), NORTH_CLEAR = POSES.of(48, 115, 90);
    private static final Pose BESIDE_HIVE = POSES.of(29, 82, 90);
    private static final Path WEST_OUT = line(WEST_FLOWER_PUSH, WEST_CLEAR).constant(WEST_FLOWER);
    private static final Path NORTH_OUT = line(NORTH_FLOWER_PUSH, NORTH_CLEAR).constant(NORTH);
    private static final Path WEST_FLOWER_TO_SOUTH_NEAR = path(WEST_OUT,
            curve(WEST_CLEAR, POSES.of(38, 34.5, 180), SOUTH_NEAR).constant(SOUTH_NEAR)); // Never turns
    private static final Path WEST_FLOWER_TO_NORTH = path(WEST_OUT,
            line(WEST_CLEAR, BESIDE_HIVE).linear(Math.toRadians(180), Math.toRadians(90)), // Turns once, between the hive and the wall
            curve(BESIDE_HIVE, POSES.of(29, 110, 180), POSES.of(46, 110, 180), NORTH).constant(NORTH)); // Then sideways to the flower
    private static final Path PUSH_NORTH = line(NORTH, NORTH_FLOWER_PUSH).constant(NORTH);
    // Under the hive, 8 in from its west side, which is the shortest way. Turns before it, far enough south that the lowered
    // flower intake stays clear of that side.
    private static final Pose UNDER_START = POSES.of(64, 30, 90), UNDER_END = POSES.of(64, 92, 90);
    private static final Path SOUTH_NEAR_TO_NORTH = path(
            line(SOUTH_NEAR, UNDER_START).linear(Math.toRadians(180), Math.toRadians(90)),
            line(UNDER_START, UNDER_END).constant(UNDER_END),
            curve(UNDER_END, POSES.of(64, 110, 180), POSES.of(48, 106, 180), NORTH).constant(NORTH)); // Sideways to the flower, without turning
    // Not to SOUTH, as the lowered flower intake would hit the wall there
    private static final Path NORTH_FLOWER_TO_SOUTH_NEAR = path(NORTH_OUT,
            curve(NORTH_CLEAR, POSES.of(48, 106, 180), POSES.of(21, 110, 180), POSES.of(28, 54, 180), POSES.of(30, 34.5, 180), SOUTH_NEAR)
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
    private boolean thirdVolley = false; // Whether it started to shoot from inside the north flower
    private boolean pushing;
    private boolean flowerDown; // From the first flower on
    private final ElapsedTime flowerTimer = new ElapsedTime(); // Time since lowering it
    private boolean goingUnder; // On the way north under the hive, until it is out again

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(SOUTH);
        robot = new Robot(hardwareMap, telemetry, follower, "Red", 180, 4, true);
        robot.setGameState(GameState.RED_SOUTH);
        robot.setVelocityByDistance(true); // It shoots from four different distances
        robot.expectTagsAt(SOUTH_NEAR);
        robot.expectTagsAt(IN_NORTH_FLOWER);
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
        follower.hold(SOUTH);
        shoot();
    }

    @Override
    public void loop() {
        robot.update();

        double y = follower.pose().y();
        if (goingUnder && y > UNDER_TO) {
            goingUnder = false;
            robot.setTracking(true);
        }
        // Never turns to the parking zone under the hive, as its side is in the way. Drives out to the north first,
        // which is also as fast as going around from anywhere on this way.
        double parkTime = y < 72 ? PARK_FROM_SOUTH : PARK_FROM_NORTH;
        if (state != State.PARK && !goingUnder && autoTimer.seconds() > parkTime) park();

        boolean tipped = robot.getGameState() != shotState;
        switch (state) {
            case DRIVE_TO_SHOOT:
                if (follower.following()) break;
                if (atWestFlower() && follower.pose().y() < 72) setState(State.CHECK_SOUTH);
                else shootIfLoaded();
                break;

            case CHECK_SOUTH: // Whether the first volley tipped the hive
                if (robot.seesTip()) robot.setGameState(GameState.RED_NORTH);
                if (robot.getGameState() == GameState.RED_NORTH && robot.getSeenBalls() > 0) {
                    goUnder(State.DRIVE_TO_SHOOT);
                } else if (robot.seesHiveState() || stateTimer.seconds() > CHECK_SOUTH_SECONDS) {
                    shootIfLoaded();
                }
                break;

            case SHOOT:
                if (y > 72) { // Stands still until the shot is over, then drives into the flower
                    lowerFlower();
                    if (tipped) robot.stop(); // Keeps the balls that are left for the other target
                    if ((!robot.isShooting() || robot.isShotEmpty()) && isFlowerIntakeDown()) {
                        if (robot.isShooting()) robot.stop();
                        if (robot.getGameState() == GameState.RED_NORTH) robot.preShoot(); // Ready for the second ram
                        volleys++;
                        startCollecting();
                    }
                } else if (tipped && volleys > 0) { // Always finishes the preloads, as the camera often misses the tags from SOUTH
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
                if (y > FLOWER_DOWN_FROM && !goingUnder) lowerFlower();
                if (!follower.following() && isFlowerIntakeDown()) startCollecting();
                break;

            case COLLECT:
                if (!atWestFlower() && robot.getGameState() == GameState.RED_NORTH) {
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
                            || stateTimer.seconds() > (atWestFlower() ? FIRST_COLLECT_SECONDS : SECOND_COLLECT_SECONDS))) {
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
        if (follower.pose().y() > 72) {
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
        if (!atWestFlower() && follower.pose().y() < 72) {
            goUnder(State.DRIVE_TO_FLOWER);
            return;
        }
        if (atWestFlower()) follower.follow(SOUTH_TO_WEST_FLOWER); // NORTH is already in front of its flower
        setState(State.DRIVE_TO_FLOWER);
    }

    /** Goes from SOUTH_NEAR to NORTH. Holds the turret on the way, which would have to turn all around to follow a target right above it. */
    private void goUnder(State next) {
        if (autoTimer.seconds() > PARK_INSTEAD_OF_UNDER) {
            park();
            return;
        }
        goingUnder = true;
        robot.setTracking(false);
        follower.follow(SOUTH_NEAR_TO_NORTH);
        if (robot.getGameState() == GameState.RED_NORTH) robot.preShoot(); // Ready when the first ball comes in
        setState(next);
    }

    /** The first flower is the west one, the second the north one. Each holds only four balls. */
    private boolean atWestFlower() {
        return volleys == 1;
    }

    /** Backs out of the flower after the ram, and then goes back in, but not fully. */
    private void ram() {
        pushing = !pushing;
        if (pushing) rams++;
        setSpeed(pushing ? RAM_SPEED : BACK_SPEED);
        if (!pushing) stopped = follower.pose();
        double out = pushing ? BACK_INCHES - RETURN_INCHES : BACK_INCHES; // From where the flower stopped it
        Pose target = atWestFlower() ? new Pose(stopped.x() + out, WEST_FLOWER.y(), WEST_FLOWER.heading())
                : new Pose(NORTH.x(), stopped.y() - out, NORTH.heading());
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
        return pose.y() < 72 ? pose.x() > WEST_FLOWER_OUT : pose.y() < NORTH_FLOWER_OUT;
    }

    /** Starts with a push into the flower. */
    private void startCollecting() {
        setSpeed(RAM_SPEED);
        follower.follow(atWestFlower() ? PUSH_WEST : PUSH_NORTH);
        rams = 1;
        pushing = true;
        ramTimer.reset();
        setState(State.COLLECT);
    }

    /** Goes to the side that is up. Spins the wheel up on the way, and takes in no more balls. */
    private void leaveFlower() {
        // Only decided here, so that the turret keeps the camera on the tags until then, and tags that show up again count
        if (atWestFlower() && robot.seesTip()) robot.setGameState(GameState.RED_NORTH);
        boolean south = robot.getGameState() == GameState.RED_SOUTH;
        setSpeed(1);
        robot.preShoot();
        if (atWestFlower()) follower.follow(south ? WEST_FLOWER_TO_SOUTH_NEAR : WEST_FLOWER_TO_NORTH);
//        else follower.follow(NORTH_FLOWER_TO_SOUTH_NEAR);
        setState(State.DRIVE_TO_SHOOT);
    }

    /** Can start from any shooting spot or flower, or on the way between them, so the path is made here. Leaves the flower intake down. */
    private void park() {
        robot.end(); // Nothing is shot after this, so the turret can turn to the back on the way
        setSpeed(1);
        Pose pose = follower.pose();
        Path out = null; // Straight back out of a flower first
        if (flowerDown && pose.y() > 72 && !isOutOfFlower(pose)) { // Curves out of the north flower without stopping
            follower.follow(curve(pose, POSES.of(48, 110, 180), POSES.of(40, 114, 180), PARK).constant(PARK));
            setState(State.PARK);
            return;
        }
        if (flowerDown && !isOutOfFlower(pose)) {
            Pose clear = WEST_CLEAR;
            out = line(pose, clear).constant(clear);
            pose = clear;
        }
        Path toPark = getParkPath(pose);
        follower.follow(out == null ? toPark : path(out, toPark));
        setState(State.PARK);
    }

    /** Turns only beside or north of the hive, so that the lowered flower intake stays clear of the hive and the walls. */
    private static Path getParkPath(Pose pose) {
        double heading = pose.heading();
        double north = heading + Math.IEEEremainder(PARK.heading() - heading, 2 * Math.PI); // The short way around
        if (pose.y() > 54) return line(pose, PARK).linear(heading, north);
        if (pose.x() > 39 && Math.cos(heading) < -0.7) { // From SOUTH_NEAR: around the hive, driving forward all the way
            return curve(pose, POSES.of(28, pose.y(), 180), POSES.of(28, 59, 180), POSES.of(28, 94, 180), POSES.of(14, 92, 180), PARK).tangent();
        }
        return path(line(pose, PARK_TURN).constant(pose),
                line(PARK_TURN, PARK_TURNED).linear(heading, north),
                curve(PARK_TURNED, POSES.of(25, 102, 180), PARK).constant(PARK));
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
