package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.GameState;

/**
 * {@link BlueNorthAuto} for the red alliance, after turning the field by half a turn: x and y are 144 minus the blue ones, headings are
 * 180 degrees more, north and south are swapped, and so are east and west. Make changes in both. On purpose it differs in
 * three ways: it always finishes the preloads and never goes under the hive right after them, it rams faster (RAM_SPEED), and it pushes 2 in deeper into the north flower.
 * In this order:
 * <ol><li>PRELOADS: fires the four preloads from the south wall.</li>
 * <li>TO_WEST_FLOWER and WEST_FLOWER: collects there. The camera watches for a tip of the hive on the way.</li>
 * <li>If it saw a tip: straight TO_NORTH, west of the hive. If not: BACK_TO_SOUTH, where CHECK_SOUTH looks again. It then goes
 *    TO_NORTH under the hive after a tip, or shoots there (SOUTH_VOLLEY), waits for a tip (SOUTH_TIP) and goes under the hive
 *    TO_NORTH_FLOWER.</li>
 * <li>The flower intake goes up on the way. NORTH_VOLLEY, if it still has its balls in the north: right at the flower, with the
 *    flower intake up. Then TO_NORTH_FLOWER backs up to lower it.</li>
 * <li>NORTH_FLOWER: collects. LAST_VOLLEY shoots from there with the flower intake up, if the north is not up after
 *    TO_LAST_SHOT. Then TO_NORTH_FLOWER backs up to lower it, and it goes on until it is time to park.</li>
 * <li>PARK in the red loading zone, at PARK_FROM_SOUTH or PARK_FROM_NORTH, from any step.</li></ol>
 * It never takes balls to a flower that it could shoot first: if some are left after a volley, it shoots once more.
 * Without balls it skips a shot. The flower intake stays down from the first flower until about halfway to the north.
 * Before init, place the robot at START_SHOOT_POSE with the intake against the south wall and the turret facing the
 * back of the robot (180 degrees).
 */
@Autonomous(name = "Red South Auto", group = "Auto")
public class RedSouthAuto extends AutoOpMode {
    private enum State {
        PRELOADS, TO_WEST_FLOWER, WEST_FLOWER, BACK_TO_SOUTH, CHECK_SOUTH, SOUTH_VOLLEY, SOUTH_TIP, TO_NORTH, NORTH_VOLLEY,
        TO_NORTH_FLOWER, NORTH_FLOWER, TO_LAST_SHOT, LAST_VOLLEY, PARK
    }

    private static final double CHECK_SECONDS = 1.3; // Shoots after this if the camera can't tell which side is up
    private static final double TIP_SECONDS = 2.5; // The hive needs time to turn over, and a tip shows 0.8 s after the tags disappear
    // Leaves a flower after this even if not full. The second is shorter, as it would be too late to shoot in the south
    // otherwise. While the north is up it stays in the second one until it is time to park.
    private static final double WEST_FLOWER_SECONDS = 4.3, NORTH_FLOWER_SECONDS = 2.4;
    private static final double RAM_SPEED = 0.8; // Compared to other driving
    // When to drop everything and park, seconds after the start. The way from the south side is longer.
    private static final double PARK_FROM_SOUTH = 26, PARK_FROM_NORTH = 27.7;
    private static final double PARK_INSTEAD_OF_UNDER = 24; // It can't park until it is out on the other side

    // Field coordinates in inches and degrees
    private static final double FLOWER_DOWN_FROM = 20; // Lowers the flower intake only above this y, as it reaches 19 in
    private static final double WEST_FLOWER_OUT = 25, NORTH_FLOWER_OUT = 117; // Out of the flower from this x or y on
    // Raises the flower intake above this y on the way north, a bit over halfway. Earlier, it could still be under the hive
    private static final double FLOWER_UP_FROM = 87;
    private static final double AT_FLOWER = 5, STOPPED = 2; // Inches from SECOND_SHOOT_POSE and in/s, for when the flower stops it earlier
    private static final double AT_CLEAR = 2; // Inches from NORTH_CLEAR at which it lowers the flower intake
    private static final double UNDER_TO = 104; // Above this y the robot is out from under the hive

    // Shooting spots, 46, 37 and 39 in from the target. START_SHOOT_POSE is also where the robot starts. SOUTH_NEAR faces the
    // west flower, as it comes from there. SECOND_SHOOT_POSE is on the other side of the hive, right at the flower there, so the
    // flower intake must be up.
    private static final Pose START_SHOOT_POSE = POSES.of(56, 10.5, -90);
    private static final Pose SOUTH_NEAR = POSES.of(56, 19, 180);
    private static final Pose SECOND_SHOOT_POSE = POSES.of(48, 125.5, 90);
    private static final Pose NORTH_CLEAR = POSES.of(48, 117, 90); // Room to lower the flower intake

    // In front of the flowers, and pushed into them. They stop the robot at about x = 17 or y = 126.
    private static final Pose WEST = POSES.of(26, 48, 180);
    private static final Pose WEST_PUSH = POSES.of(13.5, 48, 180);
    private static final Pose WEST_CLEAR = POSES.of(29, 48, 180); // Out of the flower, before any turning
    private static final Pose NORTH_PUSH = POSES.of(48, 131.5, 90);
    private static final Pose IN_NORTH_FLOWER = POSES.of(48, 127, 90); // In the middle of the pushes

    private static final Pose BESIDE_HIVE = POSES.of(29, 82, 90);
    // Under the hive, 5 in from its west side, so that the robot stays in the red half (G402). Turns before it, far enough south that the flower intake stays clear of that side
    private static final Pose UNDER_START = POSES.of(62, 30, 90), UNDER_END = POSES.of(62, 92, 90);
    // In the north part of the loading zone. Faces north, as the flower intake would hit the west wall
    private static final Pose PARK = POSES.of(14, 116, 90);
    // On the way there from the south it turns between these, beside the hive
    private static final Pose PARK_TURN = POSES.of(31, 50, 180), PARK_TURNED = POSES.of(26, 84, 90);

    // Paths, in the order they are driven. Strafes only to and from SOUTH_NEAR and to line up with the north flower, as that
    // is slower and slips more.
    private static final Path SOUTH_TO_WEST = path(
            line(START_SHOOT_POSE, POSES.of(56, 26, -90)).constant(START_SHOOT_POSE),
            curve(POSES.of(56, 26, 180), POSES.of(42, 38, 180), POSES.of(38, 47, 180), WEST).tangent()); // Turns first
    private static final Path WEST_IN = line(WEST, WEST_PUSH).constant(WEST);
    private static final Path WEST_OUT = line(WEST_PUSH, WEST_CLEAR).constant(WEST);
    private static final Path WEST_TO_SOUTH_NEAR = path(WEST_OUT,
            curve(WEST_CLEAR, POSES.of(38, 34.5, 180), SOUTH_NEAR).constant(SOUTH_NEAR)); // Never turns
    private static final Path WEST_TO_NORTH = path(WEST_OUT,
            line(WEST_CLEAR, BESIDE_HIVE).linear(Math.toRadians(180), Math.toRadians(90)), // Turns once, between the hive and the wall
            curve(BESIDE_HIVE, POSES.of(29, 110, 180), POSES.of(48, 108, 180), SECOND_SHOOT_POSE) // Then sideways, and straight in
                    .constant(SECOND_SHOOT_POSE));
    private static final Path SOUTH_NEAR_TO_NORTH = underHiveTo(SECOND_SHOOT_POSE);
    private static final Path SOUTH_NEAR_TO_NORTH_CLEAR = underHiveTo(NORTH_CLEAR); // Leaves room to lower the flower intake
    private static final Path NORTH_IN = line(NORTH_CLEAR, NORTH_PUSH).constant(SECOND_SHOOT_POSE);

    private FlowerRam flowerRam;
    private State state;
    private boolean shotInFlower = false; // Whether it started to shoot from inside the north flower
    private boolean lastVolleyDone = false;
    private boolean goingUnder = false; // On the way north under the hive, until it is out again

    /** From SOUTH_NEAR under the hive, and then sideways to the flower. */
    private static Path underHiveTo(Pose end) {
        return path(
                line(SOUTH_NEAR, UNDER_START).linear(Math.toRadians(180), Math.toRadians(90)),
                line(UNDER_START, UNDER_END).constant(UNDER_END),
                curve(UNDER_END, POSES.of(62, 110, 180), POSES.of(48, 106, 180), end).constant(SECOND_SHOOT_POSE));
    }

    @Override
    public void init() {
        createRobot(START_SHOOT_POSE, "Red", 4, false); // Most real runs saw no tags here at first
        flowerRam = new FlowerRam(robot, RAM_SPEED);
        robot.setGameState(GameState.RED_SOUTH);
        robot.expectTagsAt(SOUTH_NEAR);
        robot.expectTagsAt(IN_NORTH_FLOWER);
    }

    @Override
    public void start() {
        super.start();
        robot.flowerUp();
        follower.hold(START_SHOOT_POSE);
        shootStartSide(State.PRELOADS);
    }

    @Override
    public void loop() {
        robot.update();
        if (goingUnder && follower.pose().y() > UNDER_TO) {
            goingUnder = false;
            robot.setTracking(true);
        }
        if (isTimeToPark()) park();

        switch (state) {
            case PRELOADS: finishPreloads(); break;
            case TO_WEST_FLOWER: driveToWestFlower(); break;
            case WEST_FLOWER: collectWest(); break;
            case BACK_TO_SOUTH:
                if (!follower.following()) setState(State.CHECK_SOUTH);
                break;
            case CHECK_SOUTH: checkSouth(); break;
            case SOUTH_VOLLEY: finishSouthVolley(); break;
            case SOUTH_TIP: // Stays, because a tip can only be seen from where the tags were seen
                if (isTipped() || stateTimer.seconds() > TIP_SECONDS) goUnder();
                break;
            case TO_NORTH: driveToNorth(); break;
            case NORTH_VOLLEY:
            case LAST_VOLLEY: finishNorthVolley(); break;
            case TO_NORTH_FLOWER: driveToNorthFlower(); break;
            case NORTH_FLOWER: collectNorth(); break;
            case TO_LAST_SHOT: startLastVolley(); break;
            case PARK: break;
        }
        showTelemetry(state);
    }

    // ---- Preloads and west flower

    private void finishPreloads() {
        if (robot.isShooting() || shootAgain()) return; // Even after a tip, as the camera often misses the tags from START_SHOOT_POSE
        follower.follow(SOUTH_TO_WEST);
        setState(State.TO_WEST_FLOWER);
    }

    private void driveToWestFlower() {
        robot.intake(); // Already running when it reaches the flower
        if (follower.pose().y() > FLOWER_DOWN_FROM) robot.flowerDown(); // It stays down until the way to the other side
        if (follower.following() || !robot.isFlowerReady()) return;
        flowerRam.start(WEST_IN, WEST);
        setState(State.WEST_FLOWER);
    }

    /** Then goes to the side that is up. */
    private void collectWest() {
        robot.intake();
        boolean done = robot.isFull() || stateTimer.seconds() > WEST_FLOWER_SECONDS;
        if (!done) {
            flowerRam.update();
            return;
        }
        // Only decided here, so that the turret keeps the camera on the tags until then, and tags that show up again count
        if (robot.seesTip()) robot.setGameState(GameState.RED_NORTH);
        robot.setPathSpeed(1);
        robot.preShoot();
        follower.follow(isNorthUp() ? WEST_TO_NORTH : WEST_TO_SOUTH_NEAR);
        setState(isNorthUp() ? State.TO_NORTH : State.BACK_TO_SOUTH);
    }

    // ---- South, if it saw no tip at the west flower

    /** Whether the preloads tipped the hive. */
    private void checkSouth() {
        if (robot.seesTip()) robot.setGameState(GameState.RED_NORTH);
        boolean hasBalls = robot.getSeenBalls() > 0;
        boolean decided = robot.seesHiveState() || stateTimer.seconds() > CHECK_SECONDS;
        if (isNorthUp() && hasBalls) {
            goUnder();
        } else if (decided && hasBalls) {
            shootStartSide(State.SOUTH_VOLLEY);
        } else if (decided) {
            robot.stopPreShoot();
            goUnder();
        }
    }

    private void finishSouthVolley() {
        if (isTipped()) {
            robot.stop(); // Keeps the balls that are left for the other side
            goUnder();
        } else if (!robot.isShooting() && !shootAgain()) {
            setState(State.SOUTH_TIP);
        }
    }

    /**
     * Goes from SOUTH_NEAR to the other side: to the shooting spot if it has balls for it, and else to the flower. Holds the
     * turret on the way, which would have to turn all around to follow a target right above it.
     */
    private void goUnder() {
        if (autoTimer.seconds() > PARK_INSTEAD_OF_UNDER) {
            park();
            return;
        }
        goingUnder = true;
        robot.setTracking(false);
        boolean shootFirst = isNorthUp() && robot.getSeenBalls() > 0;
        follower.follow(shootFirst ? SOUTH_NEAR_TO_NORTH : SOUTH_NEAR_TO_NORTH_CLEAR);
        if (isNorthUp()) robot.preShoot(); // Ready when the first ball comes in
        setState(shootFirst ? State.TO_NORTH : State.TO_NORTH_FLOWER);
    }

    // ---- North

    /** All the way to the flower, with the flower intake up. */
    private void driveToNorth() {
        raiseFlowerOnTheWay();
        if (follower.following() && !isAtNorthFlower()) return;
        if (robot.getSeenBalls() > 0) {
            shootSecondSide(State.NORTH_VOLLEY);
        } else {
            robot.stopPreShoot();
            backUp();
        }
    }

    private void raiseFlowerOnTheWay() {
        if (follower.pose().y() > FLOWER_UP_FROM && robot.isFlowerDown()) robot.flowerUp();
    }

    /** Whether the flower has stopped the robot, maybe before SECOND_SHOOT_POSE. */
    private boolean isAtNorthFlower() {
        return getDistance(SECOND_SHOOT_POSE) < AT_FLOWER && robot.getSpeed() < STOPPED;
    }

    /** Stands still until the shot is over, then collects from the flower. */
    private void finishNorthVolley() {
        if (isTipped()) robot.stop(); // Keeps the balls that are left for the other side
        if (robot.isShooting() && !robot.isShotEmpty()) return;
        if (robot.isShooting()) robot.stop();
        if (!isTipped() && shootAgain()) return;
        if (isNorthUp()) robot.preShoot(); // Ready for the balls from the flower
        if (state == State.LAST_VOLLEY) lastVolleyDone = true;
        backUp(); // The flower intake is up, and needs room to go down
    }

    private void backUp() {
        follower.follow(line(follower.pose(), NORTH_CLEAR).constant(SECOND_SHOOT_POSE));
        setState(State.TO_NORTH_FLOWER);
    }

    /** From the south or from right at the flower to NORTH_CLEAR, where it lowers the flower intake. */
    private void driveToNorthFlower() {
        robot.intake(); // Already running when it reaches the flower
        if (goingUnder) raiseFlowerOnTheWay();
        if (follower.following()) return;
        // Not while it is still sliding, as the flower intake would land on the flower
        if (!robot.isFlowerDown() && getDistance(NORTH_CLEAR) > AT_CLEAR) return;
        robot.flowerDown();
        if (robot.isFlowerReady()) startNorthFlower();
    }

    private void startNorthFlower() {
        flowerRam.start(NORTH_IN, SECOND_SHOOT_POSE);
        setState(State.NORTH_FLOWER);
    }

    /** While the north is up, collects and shoots in turns until it is time to park. */
    private void collectNorth() {
        if (isNorthUp()) {
            shootFromFlower();
            if (state == State.LAST_VOLLEY) return;
        } else {
            if (robot.isShooting()) robot.stop(); // Tipped, so the balls would miss
            robot.intake();
            boolean done = robot.isFull() || stateTimer.seconds() > NORTH_FLOWER_SECONDS;
            // If the hive tips back after it shot from the flower, it stays and only collects until it is time to park
            if (done && !shotInFlower) {
                robot.setPathSpeed(1);
                robot.preShoot();
                setState(State.TO_LAST_SHOT);
                return;
            }
        }
        flowerRam.update();
    }

    /** Collects, and raises the flower intake for the volley. finishNorthVolley() then goes back for more. */
    private void shootFromFlower() {
        robot.intake();
        boolean full = robot.isFull() && robot.getSpeed() < STOPPED; // No need to wait for more
        if (!full && !(flowerRam.hasReturned() && robot.hasBalls())) return;
        shotInFlower = true;
        shootAtFlower();
    }

    /** With the flower intake up. Stops pushing, as the robot would slide into the flower then. */
    private void shootAtFlower() {
        follower.hold(follower.pose());
        robot.setPathSpeed(1);
        robot.flowerUp();
        shootSecondSide(State.LAST_VOLLEY);
    }

    /** Stays at the flower, which is near enough to SECOND_SHOOT_POSE to shoot from. */
    private void startLastVolley() {
        if (robot.getSpeed() > STOPPED) return; // Not by the path, as it never ends while the flower is in the way
        if (robot.getSeenBalls() > 0) {
            shootAtFlower();
            return;
        }
        robot.stopPreShoot();
        if (lastVolleyDone) setState(State.TO_NORTH_FLOWER);
        else park();
    }

    // ---- Parking

    /** Never under the hive, as its side is in the way. It drives out to the north first, which is also as fast. */
    private boolean isTimeToPark() {
        double parkTime = isInSouth() ? PARK_FROM_SOUTH : PARK_FROM_NORTH;
        return state != State.PARK && !goingUnder && autoTimer.seconds() > parkTime;
    }

    /** Can start from any shooting spot or flower, or on the way between them. Leaves the flower intake as it is. */
    private void park() {
        robot.end(); // Nothing is shot after this, so the turret can turn to the back on the way
        robot.setPathSpeed(1);
        follower.follow(getParkPath(follower.pose()));
        setState(State.PARK);
    }

    private Path getParkPath(Pose pose) {
        boolean inFlower = (robot.isFlowerDown() || isInNorth()) && !isOutOfFlower(pose);
        if (!inFlower) return getFreeParkPath(pose);
        if (isInNorth()) { // Curves out of the flower without stopping
            return curve(pose, POSES.of(48, 110, 180), POSES.of(40, 114, 180), PARK).constant(PARK);
        }
        return path(line(pose, WEST_CLEAR).constant(WEST_CLEAR), getFreeParkPath(WEST_CLEAR));
    }

    /** Turns only beside or north of the hive, so that the lowered flower intake stays clear of the hive and the walls. */
    private static Path getFreeParkPath(Pose pose) {
        double heading = pose.heading();
        double north = heading + Field.wrap(PARK.heading() - heading); // The short way around
        if (pose.y() > 54) return line(pose, PARK).linear(heading, north);

        boolean facesWest = Math.cos(heading) < -0.7;
        if (pose.x() > 39 && facesWest) { // From SOUTH_NEAR: around the hive, driving forward all the way
            return curve(pose, POSES.of(28, pose.y(), 180), POSES.of(28, 59, 180), POSES.of(28, 94, 180), POSES.of(14, 92, 180), PARK).tangent();
        }
        return path(line(pose, PARK_TURN).constant(pose),
                line(PARK_TURN, PARK_TURNED).linear(heading, north),
                curve(PARK_TURNED, POSES.of(25, 102, 180), PARK).constant(PARK));
    }

    /** Whether the robot can turn or move sideways without catching the lowered flower intake on a flower. */
    private static boolean isOutOfFlower(Pose pose) {
        return pose.y() < Field.HIVE_Y ? pose.x() > WEST_FLOWER_OUT : pose.y() < NORTH_FLOWER_OUT;
    }

    // ---- Helpers

    private double getDistance(Pose target) {
        return Field.getDistance(follower.pose(), target);
    }

    private void shootStartSide(State next) {
        startVolley(false);
        setState(next);
    }

    private void shootSecondSide(State next) {
        startVolley(true);
        robot.preShoot(); // Keeps the wheel running after the shot, for the next balls
        setState(next);
    }

    private boolean isNorthUp() {
        return robot.getGameState() == GameState.RED_NORTH;
    }

    private void setState(State newState) {
        state = newState;
        stateTimer.reset();
        robot.logEvent(newState.toString());
    }
}
