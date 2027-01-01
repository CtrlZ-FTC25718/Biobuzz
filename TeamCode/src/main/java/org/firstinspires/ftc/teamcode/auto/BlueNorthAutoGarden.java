package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.GameState;
import org.firstinspires.ftc.teamcode.robot.Robot;

/**
 * Like {@link BlueNorthAuto}, but starts with the four pollen of the blue garden, in the north east corner. In this order:
 * <ol><li>PRELOADS: fires the four preloads from the north wall.</li>
 * <li>TO_GARDEN and GARDEN: slides along the north wall at an angle and turns in the corner, which traps the pollen.</li>
 * <li>If the camera saw a tip of the hive by then: straight TO_SOUTH, east of the hive. If not: CHECK_HIVE back at NORTH_NEAR,
 *    NORTH_VOLLEY and NORTH_TIP, and then TO_SOUTH under the hive after a tip, or TO_EAST_FLOWER.</li>
 * <li>SOUTH_VOLLEY, then SOUTH_FLOWER: shoots what it collects there while the south is up.</li>
 * <li>If there is time: TO_EAST_FLOWER, EAST_FLOWER, TO_LAST_SHOT and LAST_VOLLEY. Mostly while the hive has not tipped.</li>
 * <li>PARK in the blue loading zone, from any step, as late as the way there allows.</li></ol>
 * It never takes balls to a flower that it could shoot first: if some are left after a volley, it shoots once more.
 * The flower intake stays down from the first flower on.
 * Before init, place the robot at START_SHOOT_POSE with the intake against the north wall and the turret facing the
 * back of the robot (180 degrees).
 */
@Autonomous(name = "Blue North Auto Garden", group = "Auto")
public class BlueNorthAutoGarden extends AutoOpMode {
    private enum State {
        PRELOADS, TO_GARDEN, GARDEN, CHECK_HIVE, NORTH_VOLLEY, NORTH_TIP, TO_SOUTH, SOUTH_VOLLEY, SOUTH_FLOWER,
        TO_EAST_FLOWER, EAST_FLOWER, TO_LAST_SHOT, LAST_VOLLEY, PARK
    }

    private static final double CHECK_SECONDS = 1.3; // It takes 0.8 s to see a tip. Shoots at the north if it can't tell
    private static final double TIP_SECONDS = 2.8; // After the north volley. The hive also needs time to turn over
    // Leaves each place after this even if not full
    private static final double GARDEN_SECONDS = 4.2; // About 1.3 to get to the corner, 0.6 to turn, and the rest to take in the pollen
    private static final double FIRST_FLOWER_SECONDS = 4.3, SECOND_FLOWER_SECONDS = 3.4;
    // Speeds compared to normal driving, which is 1. Above that the robot takes long to settle if the loop is slow
    private static final double GARDEN_SPEED = 0.5, FLOWER_SPEED = 0.62;

    // Latest times to leave for somewhere else and still shoot there before parking
    private static final double LAST_SOUTH_TO_EAST = 16.5, LAST_SOUTH_TO_NORTH = 20.5, LAST_EAST_TO_NORTH = 22, LAST_NORTH_TO_SOUTH = 22.5;
    // For parking as late as possible, see getParkSeconds()
    private static final double PARKED_BY = 29, PARK_SPEED = 40, PARK_EXTRA_SECONDS = 0.5;
    private static final double PARK_TURN_SECONDS = 0.9; // More from the east flower with the flower intake down, as it turns
    private static final double BACK_OUT_INCHES = 12; // More from inside a flower

    // Field coordinates in inches and degrees
    private static final double EAST_FLOWER_OUT = 119, SOUTH_FLOWER_OUT = 27; // Out of the flower from this x or y on
    private static final double UNDER_SOUTH_END = 40, UNDER_NORTH_END = 100; // Out from under the hive beyond these y

    // The garden: the pollen lie in a row along the north wall, from the corner to about x = 133. The robot slides east with
    // its left front corner on that wall, until its right front corner touches the east wall. It then turns to face east with
    // both corners staying on the walls, which closes off the corner of the field with the pollen in it.
    private static final double GARDEN_ANGLE = 45; // Degrees, while it slides
    private static final double WALL_PRESS = 0.6; // Aims this far into the walls to stay in touch with them. More presses harder
    private static final double SLIDE_SECONDS = 2.2; // Turns after this at the latest, even if it is not in the corner
    private static final double STOPPED_SPEED = 3; // Slower than this in in/s, the east wall has stopped it
    private static final double TURN_SECONDS = 0.6; // Slow enough that the left corner stays on the wall, so that no ball gets past it
    private static final Pose GARDEN_FRONT = POSES.of(112, 129, GARDEN_ANGLE); // Farther from the wall, in case it overshoots
    private static final Pose GARDEN_CORNER = getCornerPose(GARDEN_ANGLE); // Both front corners touch the walls
    private static final Pose GARDEN_ROW = new Pose(119, GARDEN_CORNER.y(), GARDEN_CORNER.heading()); // On the wall from here on
    private static final Pose GARDEN = getCornerPose(0); // Turned east, with the front and the left side on the walls
    private static final Pose GARDEN_CLEAR = POSES.of(117, 116, 0); // Away from the wall, before turning

    // Shooting spots and flowers as in BlueNorthAuto, except that NORTH_NEAR is closer to the hive
    private static final Pose START_SHOOT_POSE = POSES.of(88, 133.5, 90);
    private static final Pose NORTH_NEAR = POSES.of(88, 109.5, 0);
    private static final Pose SECOND_SHOOT_POSE = POSES.of(96, 25, -90);
    private static final Pose SOUTH_PUSH = POSES.of(96, 14.5, -90);
    private static final Pose IN_SOUTH_FLOWER = POSES.of(96, 17, -90); // In the middle of the pushes
    private static final Pose SOUTH_CLEAR = POSES.of(96, 29, -90); // Out of the flower, before any turning
    private static final Pose EAST = POSES.of(118, 96, 0);
    private static final Pose EAST_PUSH = POSES.of(127.5, 96, 0);
    private static final Pose EAST_CLEAR = POSES.of(115, 96, 0);

    // Under and beside the hive. With the flower intake down it turns at UNDER_TURN, as it would hit the hive at UNDER_START
    private static final Pose UNDER_START = POSES.of(82, 99, -90), UNDER_TURN = POSES.of(82, 114, -90), UNDER_END = POSES.of(82, 52, -90);
    private static final Pose TURNED_SOUTH = POSES.of(115, 62, -90);
    private static final Pose BESIDE_HIVE = POSES.of(117, 90, 0); // Between the hive and the east flower
    private static final Pose PARK = POSES.of(130, 28, 0);
    // With the flower intake down it turns between these to park, as it would hit the east wall at 0 degrees
    private static final Pose PARK_TURN = POSES.of(113, 94, 0), PARK_TURNED = POSES.of(118, 60, -90);

    // Paths from the north and the garden
    private static final Path NORTH_TO_GARDEN = path(
            line(START_SHOOT_POSE, POSES.of(94, 124, 0)).linear(Math.toRadians(90), Math.toRadians(GARDEN_ANGLE)), // Turns away from the wall
            curve(POSES.of(94, 124, 0), POSES.of(103, 124, 0), POSES.of(104, 129, 0), GARDEN_FRONT).constant(GARDEN_FRONT));
    private static final Path GARDEN_IN = path(
            line(GARDEN_FRONT, GARDEN_ROW).constant(GARDEN_FRONT),
            line(GARDEN_ROW, GARDEN_CORNER).constant(GARDEN_FRONT));
    private static final Path GARDEN_TO_NORTH_NEAR =
            curve(GARDEN, POSES.of(118, 132, 0), POSES.of(106, 109.5, 0), NORTH_NEAR).constant(GARDEN); // Backward, never turns
    private static final Path NORTH_NEAR_TO_EAST = curve(NORTH_NEAR, POSES.of(106, 109.5, 0), EAST).constant(EAST);

    // Paths to the south. The last part goes sideways to the flower, without turning
    private static final Path UNDER_END_TO_SOUTH =
            curve(UNDER_END, POSES.of(82, 34, 0), POSES.of(96, 38, 0), SECOND_SHOOT_POSE).constant(SECOND_SHOOT_POSE);
    private static final Path BESIDE_HIVE_TO_SOUTH =
            curve(TURNED_SOUTH, POSES.of(115, 34, 0), POSES.of(98, 34, 0), SECOND_SHOOT_POSE).constant(SECOND_SHOOT_POSE);
    private static final Path NORTH_NEAR_TO_SOUTH = underHiveFrom(UNDER_START);
    private static final Path NORTH_NEAR_TO_SOUTH_DOWN = underHiveFrom(UNDER_TURN); // With the flower intake down
    private static final Path GARDEN_TO_SOUTH = path(
            curve(GARDEN, POSES.of(122, 134, 0), POSES.of(117, 128, 0), GARDEN_CLEAR).constant(GARDEN),
            line(GARDEN_CLEAR, TURNED_SOUTH).linear(Math.toRadians(0), Math.toRadians(-90)),
            BESIDE_HIVE_TO_SOUTH);

    // Paths into and between the flowers
    private static final Path SOUTH_IN = line(SECOND_SHOOT_POSE, SOUTH_PUSH).constant(SECOND_SHOOT_POSE);
    private static final Path SOUTH_OUT = line(SOUTH_PUSH, SOUTH_CLEAR).constant(SECOND_SHOOT_POSE);
    private static final Path SOUTH_TO_EAST = path(SOUTH_OUT,
            curve(SOUTH_CLEAR, POSES.of(96, 38, 0), POSES.of(115, 34, 0), POSES.of(114, 68, 0)).reverseTangent(),
            line(POSES.of(114, 68, 0), EAST).linear(Math.toRadians(-88), Math.toRadians(0)));
    private static final Path SOUTH_TO_NORTH_NEAR = path(SOUTH_OUT, // Under the hive, with the flower intake down
            curve(SOUTH_CLEAR, POSES.of(96, 44, 0), POSES.of(82, 36, 0), UNDER_END).reverseTangent(),
            line(UNDER_END, UNDER_TURN).constant(UNDER_END),
            line(UNDER_TURN, NORTH_NEAR).linear(Math.toRadians(-90), Math.toRadians(0)));
    private static final Path EAST_IN = line(EAST, EAST_PUSH).constant(EAST);
    private static final Path EAST_OUT = line(EAST_PUSH, EAST_CLEAR).constant(EAST);
    private static final Path EAST_TO_NORTH_NEAR = path(EAST_OUT,
            curve(EAST_CLEAR, POSES.of(106, 109.5, 0), NORTH_NEAR).constant(EAST)); // Never turns
    private static final Path EAST_TO_SOUTH = path(EAST_OUT,
            line(EAST_CLEAR, TURNED_SOUTH).linear(Math.toRadians(0), Math.toRadians(-90)),
            BESIDE_HIVE_TO_SOUTH);

    private final ElapsedTime turnTimer = new ElapsedTime(); // Time since it started to turn in the garden
    private FlowerRam flowerRam;
    private State state;
    private boolean turning = false; // Whether it is past the slide in the garden
    private boolean leftFirstFlower = false;
    private boolean underHive = false; // On the way under the hive, until it is out again
    private boolean goingSouth; // Which way it goes under the hive

    /** From NORTH_NEAR to SECOND_SHOOT_POSE. @param turned Where it faces south and goes under the hive */
    private static Path underHiveFrom(Pose turned) {
        return path(
                line(NORTH_NEAR, turned).linear(Math.toRadians(0), Math.toRadians(-90)),
                line(turned, UNDER_END).constant(UNDER_END),
                UNDER_END_TO_SOUTH);
    }

    @Override
    public void init() {
        createRobot(START_SHOOT_POSE, "Blue", 4, true);
        flowerRam = new FlowerRam(robot, FLOWER_SPEED);
        robot.setGameState(GameState.BLUE_NORTH);
        robot.expectTagsAt(NORTH_NEAR);
        robot.expectTagsAt(IN_SOUTH_FLOWER);
    }

    @Override
    public void start() {
        super.start();
        robot.flowerUp();
        follower.hold(START_SHOOT_POSE);
        shoot(State.PRELOADS);
    }

    @Override
    public void loop() {
        robot.update();
        if (underHive && isOutFromUnder()) {
            underHive = false;
            robot.setTracking(true);
        }
        if (isTimeToPark()) park();

        switch (state) {
            case PRELOADS: finishPreloads(); break;
            case TO_GARDEN: driveToGarden(); break;
            case GARDEN: collectGarden(); break;
            case CHECK_HIVE: checkHive(); break;
            case NORTH_VOLLEY: finishNorthVolley(); break;
            case NORTH_TIP: // Stays, because a tip can only be seen from where the tags are visible
                if (isTipped()) goSouthUnder(NORTH_NEAR_TO_SOUTH, State.TO_SOUTH);
                else if (stateTimer.seconds() > TIP_SECONDS) goToEastFlower(NORTH_NEAR_TO_EAST);
                break;
            case TO_SOUTH: driveToSouth(); break;
            case SOUTH_VOLLEY: finishSouthVolley(); break;
            case SOUTH_FLOWER: collectSouth(); break;
            case TO_EAST_FLOWER: driveToEastFlower(); break;
            case EAST_FLOWER: collectEast(); break;
            case TO_LAST_SHOT: driveToLastShot(); break;
            case LAST_VOLLEY: finishLastVolley(); break;
            case PARK: break;
        }
        showTelemetry(state);
    }

    // ---- Preloads and garden

    private void finishPreloads() {
        if (!isTipped() && (robot.isShooting() || shootAgain())) return;
        robot.stop(); // Keeps any balls that are left. The tip is checked after the garden
        drive(NORTH_TO_GARDEN, State.TO_GARDEN);
    }

    private void driveToGarden() {
        robot.intake();
        if (follower.following()) return;
        robot.setPathSpeed(GARDEN_SPEED);
        follower.follow(GARDEN_IN);
        setState(State.GARDEN);
    }

    private void collectGarden() {
        robot.intake();
        boolean done = robot.isFull() || stateTimer.seconds() > GARDEN_SECONDS;
        if (!done) {
            trapPollen();
            return;
        }
        robot.rejectBalls();
        robot.preShoot();
        // Not by the game state, as the camera often misses the tags from the corner. seesTip() does not count there.
        if (robot.seesTip()) {
            robot.setGameState(GameState.BLUE_SOUTH);
            drive(GARDEN_TO_SOUTH, State.TO_SOUTH);
        } else {
            drive(GARDEN_TO_NORTH_NEAR, State.CHECK_HIVE);
        }
    }

    /** Slides until the right corner is at the east wall, then turns to face east and stays, with both front corners on the walls. */
    private void trapPollen() {
        if (!turning) {
            if (isSliding()) return;
            turning = true;
            turnTimer.reset();
            robot.logEvent("GARDEN TURN");
        }
        double angle = GARDEN_ANGLE * Math.max(0, 1 - turnTimer.seconds() / TURN_SECONDS);
        follower.hold(getCornerPose(angle));
    }

    private boolean isSliding() {
        boolean atWall = follower.pose().x() > GARDEN_CORNER.x() - 2 && robot.getSpeed() < STOPPED_SPEED;
        return follower.following() && !atWall && stateTimer.seconds() < SLIDE_SECONDS;
    }

    /** Where the robot touches the north wall with its left front corner and the east wall with the right one. Angle in degrees, 0 to 45. */
    private static Pose getCornerPose(double angle) {
        double cos = Math.cos(Math.toRadians(angle)), sin = Math.sin(Math.toRadians(angle));
        return POSES.of(Field.SIZE + WALL_PRESS - Robot.FRONT * cos - Robot.SIDE * sin,
                Field.SIZE + WALL_PRESS - Robot.FRONT * sin - Robot.SIDE * cos, angle);
    }

    // ---- North, if the hive has not tipped

    private void checkHive() {
        if (follower.following()) {
            stateTimer.reset();
        } else if (isSouthUp() || robot.seesTip()) {
            robot.setGameState(GameState.BLUE_SOUTH);
            goSouthUnder(NORTH_NEAR_TO_SOUTH, State.TO_SOUTH);
        } else if (robot.seesHiveState() || stateTimer.seconds() > CHECK_SECONDS) {
            if (robot.getSeenBalls() > 0) shoot(State.NORTH_VOLLEY);
            else goToEastFlower(NORTH_NEAR_TO_EAST);
        }
    }

    private void finishNorthVolley() {
        if (isTipped()) {
            robot.stop();
            goSouthUnder(NORTH_NEAR_TO_SOUTH, State.TO_SOUTH);
        } else if (!robot.isShooting() && !shootAgain()) {
            setState(State.NORTH_TIP);
        }
    }

    // ---- South

    private void driveToSouth() {
        if (follower.following()) return;
        if (robot.getSeenBalls() > 0) {
            shoot(State.SOUTH_VOLLEY);
            robot.preShoot(); // Keeps the wheel running after the shot, for the balls of the flower
        } else {
            robot.flowerDown();
            if (robot.isFlowerReady()) startCollecting(SOUTH_IN, SECOND_SHOOT_POSE, State.SOUTH_FLOWER);
        }
    }

    /** Stands still until the shot is over. */
    private void finishSouthVolley() {
        robot.flowerDown();
        if (isTipped()) robot.stop();
        else if (!robot.isShooting() && shootAgain()) return;
        if (!robot.isShooting() && robot.isFlowerReady()) startCollecting(SOUTH_IN, SECOND_SHOOT_POSE, State.SOUTH_FLOWER);
    }

    private void collectSouth() {
        if (!isSouthUp()) {
            if (robot.isShooting()) { // Tipped, so it collects for the north from now on
                robot.stop();
                stateTimer.reset();
            }
            robot.intake();
        } else if (!flowerRam.isBackIn()) {
            robot.intake();
        } else if (!robot.isShooting()) {
            robot.shootWhileCollecting();
        }

        double time = autoTimer.seconds();
        if (isDoneInSouth(time)) leaveSouth(time);
        else flowerRam.update();
    }

    /** Whether it is done here and can still shoot somewhere else. Otherwise it stays, and shoots if the south is up. */
    private boolean isDoneInSouth(double time) {
        if (isSouthUp() && robot.hasBalls()) return false; // Shoots them first
        boolean fullForNorth = !isSouthUp() && robot.isFull();
        // The last chance to shoot the balls it has at the north
        boolean lastChance = !isSouthUp() && time > LAST_SOUTH_TO_NORTH - 0.3 && robot.getSeenBalls() > 0;
        boolean collected = stateTimer.seconds() >= getFlowerSeconds();
        if (!fullForNorth && !lastChance && !collected) return false;

        boolean canGoNorth = !isSouthUp() && time <= LAST_SOUTH_TO_NORTH;
        return shouldGoEast(time) || canGoNorth;
    }

    /** To the east flower for more balls, unless it has some to shoot at the north first. */
    private boolean shouldGoEast(double time) {
        return !robot.hasBalls() && time < LAST_SOUTH_TO_EAST;
    }

    private void leaveSouth(double time) {
        boolean goEast = shouldGoEast(time);
        robot.stop();
        leftFirstFlower = true;
        robot.rejectBalls();
        if (goEast) {
            goToEastFlower(SOUTH_TO_EAST);
        } else {
            goUnder(SOUTH_TO_NORTH_NEAR, false, State.TO_LAST_SHOT);
            robot.preShoot();
        }
    }

    // ---- East flower and last volley

    private void goToEastFlower(Path way) {
        robot.stopPreShoot();
        drive(way, State.TO_EAST_FLOWER);
    }

    private void driveToEastFlower() {
        robot.intake();
        if (isInNorth()) robot.flowerDown();
        if (!follower.following() && robot.isFlowerReady()) startCollecting(EAST_IN, EAST, State.EAST_FLOWER);
    }

    private void collectEast() {
        robot.intake();
        boolean done = robot.isFull() || stateTimer.seconds() > getFlowerSeconds() || autoTimer.seconds() > LAST_EAST_TO_NORTH;
        if (!done) {
            flowerRam.update();
            return;
        }
        leftFirstFlower = true;
        robot.rejectBalls();
        robot.preShoot();
        if (robot.seesTip()) robot.setGameState(GameState.BLUE_SOUTH);
        drive(isSouthUp() ? EAST_TO_SOUTH : EAST_TO_NORTH_NEAR, State.TO_LAST_SHOT);
    }

    private void driveToLastShot() {
        if (follower.following()) return;
        boolean wrongSide = !isInSouth() && isSouthUp();
        if (robot.getSeenBalls() == 0) park();
        else if (!wrongSide) shoot(State.LAST_VOLLEY);
        else if (autoTimer.seconds() < LAST_NORTH_TO_SOUTH) goSouthUnder(NORTH_NEAR_TO_SOUTH_DOWN, State.TO_LAST_SHOT);
        else park();
    }

    /** Goes to the east flower again if there is time, which is only so after coming from the south. */
    private void finishLastVolley() {
        if (isTipped()) park();
        else if (robot.isShooting() || shootAgain()) return;
        else if (isInNorth() && autoTimer.seconds() < LAST_SOUTH_TO_EAST) goToEastFlower(NORTH_NEAR_TO_EAST);
        else park();
    }

    // ---- Parking

    /** Never under the hive, as its side is in the way. */
    private boolean isTimeToPark() {
        return state != State.PARK && !underHive && autoTimer.seconds() > PARKED_BY - getParkSeconds();
    }

    /** How long parking takes from here, on the safe side. */
    private double getParkSeconds() {
        Pose pose = follower.pose();
        boolean besideHive = pose.y() > BESIDE_HIVE.y();
        double way = besideHive ? Field.getDistance(pose, BESIDE_HIVE) + Field.getDistance(BESIDE_HIVE, PARK)
                : Field.getDistance(pose, PARK);
        if (isInFlower(pose)) way += BACK_OUT_INCHES;
        boolean turns = robot.isFlowerDown() && besideHive && pose.x() > 105;
        return way / PARK_SPEED + PARK_EXTRA_SECONDS + (turns ? PARK_TURN_SECONDS : 0);
    }

    /** Works from anywhere on the ways above. */
    private void park() {
        robot.end(); // Nothing is shot after this, so the turret can turn to the back on the way
        robot.setPathSpeed(1);
        follower.follow(getParkPath(follower.pose()));
        setState(State.PARK);
    }

    private Path getParkPath(Pose pose) {
        if (!isInFlower(pose)) return getFreeParkPath(pose);
        Pose clear = isInNorth() ? EAST_CLEAR : SOUTH_CLEAR;
        Pose out = POSES.of(clear.x(), clear.y(), Math.toDegrees(pose.heading()));
        return path(line(pose, clear).constant(pose), getFreeParkPath(out)); // Straight back first
    }

    private Path getFreeParkPath(Pose pose) {
        if (robot.isFlowerDown()) return getParkPathDown(pose);
        if (pose.y() < BESIDE_HIVE.y()) return line(pose, PARK).constant(pose);
        if (pose.x() < 105) return curve(pose, POSES.of(117, 116, 0), POSES.of(117, 72, 0), PARK).constant(pose); // Around the hive
        return curve(pose, BESIDE_HIVE, POSES.of(BESIDE_HIVE.x(), 60, 0), PARK).constant(pose);
    }

    /** With the flower intake down it faces south in the end, to keep it off the east wall. Turns only beside or south of the hive. */
    private static Path getParkPathDown(Pose pose) {
        double heading = pose.heading();
        double south = heading + Field.wrap(Math.toRadians(-90) - heading); // The short way around
        if (pose.y() < BESIDE_HIVE.y()) return line(pose, PARK).linear(heading, south);

        boolean facesEast = Math.cos(heading) > 0.9;
        if (pose.x() < 105 && facesEast) { // From NORTH_NEAR: around the hive, driving forward all the way
            return curve(pose, POSES.of(116, pose.y(), 0), POSES.of(116, 85, 0), POSES.of(116, 50, 0), POSES.of(130, 52, 0), PARK).tangent();
        }
        return path(line(pose, PARK_TURN).constant(pose),
                line(PARK_TURN, PARK_TURNED).linear(heading, south),
                curve(PARK_TURNED, POSES.of(119, 42, 0), PARK).constant(PARK_TURNED));
    }

    // ---- Actions used by several steps

    private void shoot(State next) {
        startVolley(false);
        setState(next);
    }

    private void drive(Path way, State next) {
        robot.setPathSpeed(1);
        follower.follow(way);
        setState(next);
    }

    private void goSouthUnder(Path way, State next) {
        goUnder(way, true, next);
    }

    /** Goes under the hive. Holds the turret on the way, which would have to turn all around to follow a target right above it. */
    private void goUnder(Path way, boolean south, State next) {
        underHive = true;
        goingSouth = south;
        robot.setTracking(false);
        drive(way, next);
    }

    /** @param flower In front of the flower and facing it */
    private void startCollecting(Path wayIn, Pose flower, State next) {
        flowerRam.start(wayIn, flower);
        setState(next);
    }

    private void setState(State newState) {
        state = newState;
        stateTimer.reset();
        robot.logEvent(newState.toString());
    }

    // ---- Questions

    private boolean isOutFromUnder() {
        Pose pose = follower.pose();
        if (goingSouth) return pose.y() < UNDER_SOUTH_END;
        // In the north it also has to turn first, or the turret would go the long way around, and the flower intake could hit
        // the hive when it parks from there
        boolean facesEast = Math.cos(pose.heading()) > 0.9;
        return pose.y() > UNDER_NORTH_END && facesEast;
    }

    private boolean isSouthUp() {
        return robot.getGameState() == GameState.BLUE_SOUTH;
    }

    /** Whether the lowered flower intake would catch on a flower if the robot turned or moved sideways. */
    private boolean isInFlower(Pose pose) {
        boolean out = pose.y() > Field.HIVE_Y ? pose.x() < EAST_FLOWER_OUT : pose.y() > SOUTH_FLOWER_OUT;
        return robot.isFlowerDown() && !out;
    }

    private double getFlowerSeconds() {
        return leftFirstFlower ? SECOND_FLOWER_SECONDS : FIRST_FLOWER_SECONDS;
    }

}
