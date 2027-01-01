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
 * In this order:
 * <ol><li>PRELOADS: fires the four preloads from the north wall.</li>
 * <li>TO_EAST_FLOWER and EAST_FLOWER: collects there. The camera watches for a tip of the hive on the way.</li>
 * <li>If it saw a tip: straight TO_SOUTH, east of the hive. If not: BACK_TO_NORTH, where CHECK_NORTH looks again. It then goes
 *    TO_SOUTH under the hive after a tip, or shoots there (NORTH_VOLLEY), waits for a tip (NORTH_TIP) and goes under the hive
 *    TO_SOUTH_FLOWER.</li>
 * <li>The flower intake goes up on the way. SOUTH_VOLLEY, if it still has its balls in the south: right at the flower, with the
 *    flower intake up. Then TO_SOUTH_FLOWER backs up to lower it.</li>
 * <li>SOUTH_FLOWER: while the south is up, it stays there and shoots what it collects. If not, it collects, and shoots once
 *    more: TO_LAST_SHOT, LAST_VOLLEY and back to SOUTH_FLOWER.</li>
 * <li>PARK in the blue loading zone, at PARK_FROM_NORTH or PARK_FROM_SOUTH, from any step.</li></ol>
 * It never takes balls to a flower that it could shoot first: if some are left after a volley, it shoots once more. If the hive
 * tips during the preloads and some are left, it goes under the hive TO_SOUTH and shoots them there.
 * Without balls it skips a shot. The flower intake stays down from the first flower until about halfway to the south.
 * {@link RedSouthAuto} is this auto on the other side of the field, so make changes in both.
 * Before init, place the robot at START_SHOOT_POSE with the intake against the north wall and the turret facing the
 * back of the robot (180 degrees).
 */
@Autonomous(name = "Blue North Auto", group = "Auto")
public class BlueNorthAuto extends AutoOpMode {
    private enum State {
        PRELOADS, TO_EAST_FLOWER, EAST_FLOWER, BACK_TO_NORTH, CHECK_NORTH, NORTH_VOLLEY, NORTH_TIP, TO_SOUTH, SOUTH_VOLLEY,
        TO_SOUTH_FLOWER, SOUTH_FLOWER, TO_LAST_SHOT, LAST_VOLLEY, PARK
    }

    private static final double CHECK_SECONDS = 1.3; // Shoots after this if the camera can't tell which side is up
    private static final double TIP_SECONDS = 2.5; // The hive needs time to turn over, and a tip shows 0.8 s after the tags disappear
    // Leaves a flower after this even if not full. The second is shorter, as it would be too late to shoot in the north
    // otherwise. While the south is up it stays in the second one until it is time to park.
    private static final double EAST_FLOWER_SECONDS = 4.3, SOUTH_FLOWER_SECONDS = 2.4;
    private static final double RAM_SPEED = 0.62; // Compared to other driving
    // When to drop everything and park, seconds after the start. The way from the north side is longer.
    private static final double PARK_FROM_NORTH = 26, PARK_FROM_SOUTH = 27.7;
    private static final double PARK_INSTEAD_OF_UNDER = 24; // It can't park until it is out on the other side

    // Field coordinates in inches and degrees
    private static final double FLOWER_DOWN_FROM = 124; // Lowers the flower intake only below this y, as it reaches 19 in
    private static final double EAST_FLOWER_OUT = 119, SOUTH_FLOWER_OUT = 27; // Out of the flower from this x or y on
    // Raises the flower intake below this y on the way south, a bit over halfway. Earlier, it could still be under the hive
    private static final double FLOWER_UP_FROM = 57;
    private static final double AT_FLOWER = 5, STOPPED = 2; // Inches from SECOND_SHOOT_POSE and in/s, for when the flower stops it earlier
    private static final double AT_CLEAR = 2; // Inches from SOUTH_CLEAR at which it lowers the flower intake
    private static final double UNDER_TO = 40; // Below this y the robot is out from under the hive

    // Shooting spots, 46, 37 and 39 in from the target. START_SHOOT_POSE is also where the robot starts. NORTH_NEAR faces the
    // east flower, as it comes from there. SECOND_SHOOT_POSE is on the other side of the hive, right at the flower there, so the
    // flower intake must be up.
    private static final Pose START_SHOOT_POSE = POSES.of(88, 133.5, 90);
    private static final Pose NORTH_NEAR = POSES.of(88, 125, 0);
    private static final Pose SECOND_SHOOT_POSE = POSES.of(96, 18.5, -90);
    private static final Pose SOUTH_CLEAR = POSES.of(96, 27, -90); // Room to lower the flower intake

    // In front of the flowers, and pushed into them. They stop the robot at about x = 127 or y = 18.
    private static final Pose EAST = POSES.of(118, 96, 0);
    private static final Pose EAST_PUSH = POSES.of(125.5, 96, 0);
    private static final Pose EAST_CLEAR = POSES.of(115, 96, 0); // Out of the flower, before any turning
    private static final Pose SOUTH_PUSH = POSES.of(94, 14.5, -90);
    private static final Pose IN_SOUTH_FLOWER = POSES.of(96, 17, -90); // In the middle of the pushes

    private static final Pose BESIDE_HIVE = POSES.of(115, 62, -90);
    // Under the hive, 5 in from its east side, so that the robot stays in the blue half (G402). Turns before it, far enough north that the flower intake stays clear of that side
    private static final Pose UNDER_START = POSES.of(82, 114, -90), UNDER_END = POSES.of(82, 52, -90);
    // In the south part of the loading zone. Faces south, as the flower intake would hit the east wall
    private static final Pose PARK = POSES.of(130, 28, -90);
    // On the way there from the north it turns between these, beside the hive
    private static final Pose PARK_TURN = POSES.of(113, 94, 0), PARK_TURNED = POSES.of(118, 60, -90);

    // Paths, in the order they are driven. Strafes only to and from NORTH_NEAR and to line up with the south flower, as that
    // is slower and slips more.
    private static final Path NORTH_TO_EAST = path(
            line(START_SHOOT_POSE, POSES.of(88, 118, 90)).constant(START_SHOOT_POSE),
            curve(POSES.of(88, 118, 0), POSES.of(102, 106, 0), POSES.of(106, 97, 0), EAST).tangent()); // Turns first
    // Instead, if the hive tips before all preloads are shot. Turns under the hive with room on both sides, as the flower intake is up
    private static final Path START_TO_SOUTH = path(
            line(START_SHOOT_POSE, POSES.of(88, 118, 90)).constant(START_SHOOT_POSE),
            line(POSES.of(88, 118, 90), POSES.of(84, 104, -90)).linear(Math.toRadians(90), Math.toRadians(-90)),
            fromUnderHiveTo(POSES.of(84, 104, -90), SECOND_SHOOT_POSE));
    private static final Path EAST_IN = line(EAST, EAST_PUSH).constant(EAST);
    private static final Path EAST_OUT = line(EAST_PUSH, EAST_CLEAR).constant(EAST);
    private static final Path EAST_TO_NORTH_NEAR = path(EAST_OUT,
            curve(EAST_CLEAR, POSES.of(106, 109.5, 0), NORTH_NEAR).constant(NORTH_NEAR)); // Never turns
    private static final Path EAST_TO_SOUTH = path(EAST_OUT,
            line(EAST_CLEAR, BESIDE_HIVE).linear(Math.toRadians(0), Math.toRadians(-90)), // Turns once, between the hive and the wall
            curve(BESIDE_HIVE, POSES.of(115, 34, 0), POSES.of(96, 36, 0), SECOND_SHOOT_POSE) // Then sideways, and straight in
                    .constant(SECOND_SHOOT_POSE));
    private static final Path NORTH_NEAR_TO_SOUTH = underHiveTo(SECOND_SHOOT_POSE);
    private static final Path NORTH_NEAR_TO_SOUTH_CLEAR = underHiveTo(SOUTH_CLEAR); // Leaves room to lower the flower intake
    private static final Path SOUTH_IN = line(SOUTH_CLEAR, SOUTH_PUSH).constant(SECOND_SHOOT_POSE);

    private FlowerRam flowerRam;
    private State state;
    private boolean shotInFlower = false; // Whether it started to shoot from inside the south flower
    private boolean lastVolleyDone = false;
    private boolean goingUnder = false; // On the way south under the hive, until it is out again

    /** From NORTH_NEAR under the hive, and then sideways to the flower. */
    private static Path underHiveTo(Pose end) {
        return path(
                line(NORTH_NEAR, UNDER_START).linear(Math.toRadians(0), Math.toRadians(-90)),
                fromUnderHiveTo(UNDER_START, end));
    }

    private static Path fromUnderHiveTo(Pose start, Pose end) {
        return path(
                line(start, UNDER_END).constant(UNDER_END),
                curve(UNDER_END, POSES.of(82, 34, 0), POSES.of(96, 38, 0), end).constant(SECOND_SHOOT_POSE));
    }

    @Override
    public void init() {
        createRobot(START_SHOOT_POSE, "Blue", 4, true);
        flowerRam = new FlowerRam(robot, RAM_SPEED);
        robot.setGameState(GameState.BLUE_NORTH);
        robot.expectTagsAt(NORTH_NEAR);
        robot.expectTagsAt(IN_SOUTH_FLOWER);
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
        if (goingUnder && follower.pose().y() < UNDER_TO) {
            goingUnder = false;
            robot.setTracking(true);
        }
        if (isTimeToPark()) park();

        switch (state) {
            case PRELOADS: finishPreloads(); break;
            case TO_EAST_FLOWER: driveToEastFlower(); break;
            case EAST_FLOWER: collectEast(); break;
            case BACK_TO_NORTH:
                if (!follower.following()) setState(State.CHECK_NORTH);
                break;
            case CHECK_NORTH: checkNorth(); break;
            case NORTH_VOLLEY: finishNorthVolley(); break;
            case NORTH_TIP: // Stays, because a tip can only be seen from where the tags were seen
                if (isTipped() || stateTimer.seconds() > TIP_SECONDS) goUnder();
                break;
            case TO_SOUTH: driveToSouth(); break;
            case SOUTH_VOLLEY:
            case LAST_VOLLEY: finishSouthVolley(); break;
            case TO_SOUTH_FLOWER: driveToSouthFlower(); break;
            case SOUTH_FLOWER: collectSouth(); break;
            case TO_LAST_SHOT: startLastVolley(); break;
            case PARK: break;
        }
        showTelemetry(state);
    }

    // ---- Preloads and east flower

    private void finishPreloads() {
        if (!isTipped() && (robot.isShooting() || shootAgain())) return;
        if (isTipped()) {
            robot.stop(); // Keeps the balls that are left for the other side
            if (robot.hasBalls()) {
                goUnder();
                return;
            }
        }
        follower.follow(NORTH_TO_EAST);
        setState(State.TO_EAST_FLOWER);
    }

    private void driveToEastFlower() {
        robot.intake(); // Already running when it reaches the flower
        if (follower.pose().y() < FLOWER_DOWN_FROM) robot.flowerDown(); // It stays down until the way to the other side
        if (follower.following() || !robot.isFlowerReady()) return;
        flowerRam.start(EAST_IN, EAST);
        setState(State.EAST_FLOWER);
    }

    /** Then goes to the side that is up. */
    private void collectEast() {
        robot.intake();
        boolean done = robot.isFull() || stateTimer.seconds() > EAST_FLOWER_SECONDS;
        if (!done) {
            flowerRam.update();
            return;
        }
        // Only decided here, so that the turret keeps the camera on the tags until then, and tags that show up again count
        if (robot.seesTip()) robot.setGameState(GameState.BLUE_SOUTH);
        robot.setPathSpeed(1);
        robot.preShoot();
        follower.follow(isSouthUp() ? EAST_TO_SOUTH : EAST_TO_NORTH_NEAR);
        setState(isSouthUp() ? State.TO_SOUTH : State.BACK_TO_NORTH);
    }

    // ---- North, if it saw no tip at the east flower

    /** Whether the preloads tipped the hive. */
    private void checkNorth() {
        if (robot.seesTip()) robot.setGameState(GameState.BLUE_SOUTH);
        boolean hasBalls = robot.getSeenBalls() > 0;
        boolean decided = robot.seesHiveState() || stateTimer.seconds() > CHECK_SECONDS;
        if (isSouthUp() && hasBalls) {
            goUnder();
        } else if (decided && hasBalls) {
            shootStartSide(State.NORTH_VOLLEY);
        } else if (decided) {
            robot.stopPreShoot();
            goUnder();
        }
    }

    private void finishNorthVolley() {
        if (isTipped()) {
            robot.stop(); // Keeps the balls that are left for the other side
            goUnder();
        } else if (!robot.isShooting() && !shootAgain()) {
            setState(State.NORTH_TIP);
        }
    }

    /**
     * Goes from NORTH_NEAR or START_SHOOT_POSE to the other side: to the shooting spot if it has balls for it, and else to the
     * flower. Holds the turret on the way, which would have to turn all around to follow a target right above it.
     */
    private void goUnder() {
        if (autoTimer.seconds() > PARK_INSTEAD_OF_UNDER) {
            park();
            return;
        }
        goingUnder = true;
        robot.setTracking(false);
        boolean shootFirst = isSouthUp() && robot.getSeenBalls() > 0;
        if (state == State.PRELOADS) follower.follow(START_TO_SOUTH);
        else follower.follow(shootFirst ? NORTH_NEAR_TO_SOUTH : NORTH_NEAR_TO_SOUTH_CLEAR);
        if (isSouthUp()) robot.preShoot(); // Ready when the first ball comes in
        setState(shootFirst || state == State.PRELOADS ? State.TO_SOUTH : State.TO_SOUTH_FLOWER);
    }

    // ---- South

    /** All the way to the flower, with the flower intake up. */
    private void driveToSouth() {
        raiseFlowerOnTheWay();
        if (follower.following() && !isAtSouthFlower()) return;
        if (robot.getSeenBalls() > 0) {
            shootSecondSide(State.SOUTH_VOLLEY);
        } else {
            robot.stopPreShoot();
            backUp();
        }
    }

    private void raiseFlowerOnTheWay() {
        if (follower.pose().y() < FLOWER_UP_FROM && robot.isFlowerDown()) robot.flowerUp();
    }

    /** Whether the flower has stopped the robot, maybe before SECOND_SHOOT_POSE. */
    private boolean isAtSouthFlower() {
        return getDistance(SECOND_SHOOT_POSE) < AT_FLOWER && robot.getSpeed() < STOPPED;
    }

    /** Stands still until the shot is over, then collects from the flower. */
    private void finishSouthVolley() {
        if (isTipped()) robot.stop(); // Keeps the balls that are left for the other side
        if (robot.isShooting() && !robot.isShotEmpty()) return;
        if (robot.isShooting()) robot.stop();
        if (!isTipped() && shootAgain()) return;
        if (isSouthUp()) robot.preShoot(); // Ready for the balls from the flower
        if (state == State.LAST_VOLLEY) lastVolleyDone = true;
        backUp(); // The flower intake is up, and needs room to go down
    }

    private void backUp() {
        follower.follow(line(follower.pose(), SOUTH_CLEAR).constant(SECOND_SHOOT_POSE));
        setState(State.TO_SOUTH_FLOWER);
    }

    /** From the north or from right at the flower to SOUTH_CLEAR, where it lowers the flower intake. */
    private void driveToSouthFlower() {
        robot.intake(); // Already running when it reaches the flower
        if (goingUnder) raiseFlowerOnTheWay();
        if (follower.following()) return;
        // Not while it is still sliding, as the flower intake would land on the flower
        if (!robot.isFlowerDown() && getDistance(SOUTH_CLEAR) > AT_CLEAR) return;
        robot.flowerDown();
        if (robot.isFlowerReady()) startSouthFlower();
    }

    private void startSouthFlower() {
        flowerRam.start(SOUTH_IN, SECOND_SHOOT_POSE);
        setState(State.SOUTH_FLOWER);
    }

    /** While the south is up, collects and shoots in turns until it is time to park. */
    private void collectSouth() {
        if (isSouthUp()) {
            shootFromFlower();
            if (state == State.LAST_VOLLEY) return;
        } else {
            if (robot.isShooting()) robot.stop(); // Tipped, so the balls would miss
            robot.intake();
            boolean done = robot.isFull() || stateTimer.seconds() > SOUTH_FLOWER_SECONDS;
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

    /** Collects, and raises the flower intake for the volley. finishSouthVolley() then goes back for more. */
    private void shootFromFlower() {
        robot.intake();
        if (!flowerRam.hasReturned() || !robot.hasBalls()) return;
        robot.flowerUp();
        shotInFlower = true;
        shootSecondSide(State.LAST_VOLLEY);
    }

    /** Stays at the flower, which is near enough to SECOND_SHOOT_POSE to shoot from. */
    private void startLastVolley() {
        if (follower.following()) return;
        if (robot.getSeenBalls() > 0) {
            robot.flowerUp();
            shootSecondSide(State.LAST_VOLLEY);
            return;
        }
        robot.stopPreShoot();
        if (lastVolleyDone) setState(State.TO_SOUTH_FLOWER);
        else park();
    }

    // ---- Parking

    /** Never under the hive, as its side is in the way. It drives out to the south first, which is also as fast. */
    private boolean isTimeToPark() {
        double parkTime = isInNorth() ? PARK_FROM_NORTH : PARK_FROM_SOUTH;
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
        boolean inFlower = (robot.isFlowerDown() || isInSouth()) && !isOutOfFlower(pose);
        if (!inFlower) return getFreeParkPath(pose);
        if (isInSouth()) { // Curves out of the flower without stopping
            return curve(pose, POSES.of(96, 34, 0), POSES.of(104, 30, 0), PARK).constant(PARK);
        }
        return path(line(pose, EAST_CLEAR).constant(EAST_CLEAR), getFreeParkPath(EAST_CLEAR));
    }

    /** Turns only beside or south of the hive, so that the lowered flower intake stays clear of the hive and the walls. */
    private static Path getFreeParkPath(Pose pose) {
        double heading = pose.heading();
        double south = heading + Field.wrap(PARK.heading() - heading); // The short way around
        if (pose.y() < 90) return line(pose, PARK).linear(heading, south);

        boolean facesEast = Math.cos(heading) > 0.7;
        if (pose.x() < 105 && facesEast) { // From NORTH_NEAR: around the hive, driving forward all the way
            return curve(pose, POSES.of(116, pose.y(), 0), POSES.of(116, 85, 0), POSES.of(116, 50, 0), POSES.of(130, 52, 0), PARK).tangent();
        }
        return path(line(pose, PARK_TURN).constant(pose),
                line(PARK_TURN, PARK_TURNED).linear(heading, south),
                curve(PARK_TURNED, POSES.of(119, 42, 0), PARK).constant(PARK));
    }

    /** Whether the robot can turn or move sideways without catching the lowered flower intake on a flower. */
    private static boolean isOutOfFlower(Pose pose) {
        return pose.y() > Field.HIVE_Y ? pose.x() < EAST_FLOWER_OUT : pose.y() > SOUTH_FLOWER_OUT;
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

    private boolean isSouthUp() {
        return robot.getGameState() == GameState.BLUE_SOUTH;
    }

    private void setState(State newState) {
        state = newState;
        stateTimer.reset();
        robot.logEvent(newState.toString());
    }
}
