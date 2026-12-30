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
 * Fires the four preloads from the north wall and collects the four pollen of the blue garden, in the north east corner,
 * by driving along the north wall. Then it checks from NORTH_NEAR whether the hive has tipped. If not, it shoots there.
 * If so, it goes south under the hive, shoots in front of the south flower, and collects from that flower and shoots at
 * the same time. Collects from the east flower and shoots at the north again when there is time for that, which is
 * mostly while the hive has not tipped. Always leaves in time to park in the blue loading zone.
 * The flower intake stays down from the first flower on, also under the hive and in the loading zone.
 * The shooting spots, velocities, flower positions and the way under the hive are the same as in BlueNorthAuto.
 * Before init, place the robot at NORTH, as for BlueNorthAuto: with the intake against the north wall and the turret
 * facing the back of the robot (180 degrees).
 */
@Autonomous(name = "Blue North Auto Garden", group = "Auto")
public class BlueNorthAutoGarden extends OpMode {
    private enum State {
        PRELOADS, TO_GARDEN, GARDEN, CHECK_HIVE, NORTH_VOLLEY, NORTH_TIP, TO_SOUTH, SOUTH_VOLLEY, SOUTH_FLOWER,
        TO_EAST_FLOWER, EAST_FLOWER, TO_LAST_SHOT, LAST_VOLLEY, PARK
    }

    private static final double CHECK_SECONDS = 1.3; // It takes 0.8 s to see a tip. Shoots at the north if it can't tell
    private static final double TIP_SECONDS = 2.8; // After the north volley. The hive also needs time to turn over
    // Leaves each place after this even if not full
    private static final double GARDEN_SECONDS = 3.2;
    private static final double FIRST_FLOWER_SECONDS = 4.3, SECOND_FLOWER_SECONDS = 2.9; // Three and two pushes
    // Pushes in, then backs off and pushes again. The first push also covers the way there.
    private static final double FIRST_PUSH_SECONDS = 1.6, BACK_SECONDS = 0.55, PUSH_SECONDS = 0.8;
    private static final double GARDEN_SPEED = 0.5, FLOWER_SPEED = 0.62; // Compared to normal driving
    private static final double DRIVE_SPEED = 1; // Between places. Above 1 the robot takes long to settle if the loop is slow, and may park late
    // Latest times to leave for somewhere else and still shoot there before parking. Later than that it stays in the
    // south flower and keeps shooting, or parks.
    private static final double LAST_SOUTH_TO_EAST = 16.5, LAST_SOUTH_TO_NORTH = 20.5, LAST_EAST_TO_NORTH = 22;
    private static final double LAST_NORTH_TO_SOUTH = 22.5;
    // Parks as late as the way from where it is allows: PARKED_BY is when it should be there
    private static final double PARKED_BY = 29, PARK_SPEED = 40, PARK_EXTRA_SECONDS = 0.5;
    private static final double PARK_TURN_SECONDS = 0.9; // More from the east flower with the flower intake down, as it turns

    // The flower intake reaches 19 in from the odometry center when down
    private static final double EAST_FLOWER_OUT = 119, SOUTH_FLOWER_OUT = 27; // It is out of the flower from this x or y on
    private static final double FLOWER_DOWN_SECONDS = 0.5; // Until it is really down

    // Under the hive the turret holds still, and the robot can not park. It is out of there beyond these y.
    private static final double UNDER_SOUTH_END = 40, UNDER_NORTH_END = 100;

    // Field coordinates in inches and degrees
    private static final PoseFactory POSES = PoseFactory.degrees();
    private static final Pose NORTH = POSES.of(88, 133.5, 90); // The same start as BlueNorthAuto
    // The pollen lie in a row along the north wall, from the corner to about x = 133. The robot drives east along that wall,
    // with its left side GARDEN_Y + 8 from the south wall, so 1.5 in off the north one, and takes them in one after the
    // other. A larger GARDEN_Y takes them in farther from the edge of the intake, but gets closer to the wall.
    private static final double GARDEN_Y = 134.5;
    private static final Pose GARDEN_FRONT = POSES.of(112, 131.5, 0); // Farther from the wall, in case it overshoots
    private static final Pose GARDEN_ROW = POSES.of(121, GARDEN_Y, 0); // Next to the wall from here on, just before the row
    private static final Pose GARDEN = POSES.of(132, GARDEN_Y, 0); // 2 in before the front touches the east wall, as it goes a little too far
    private static final Pose GARDEN_BACK = POSES.of(126, GARDEN_Y, 0);

    // From here to PARK the same as in BlueNorthAuto
    private static final Pose NORTH_NEAR = POSES.of(88, 109.5, 0);
    private static final Pose SOUTH = POSES.of(96, 25, -90);
    private static final Pose SOUTH_PUSH = POSES.of(96, 14.5, -90);
    private static final Pose SOUTH_BACK = POSES.of(96, 20.5, -90);
    private static final Pose IN_SOUTH_FLOWER = POSES.of(96, 17, -90); // In the middle of the pushes
    private static final Pose SOUTH_CLEAR = POSES.of(96, 29, -90); // Out of the flower, before any turning
    private static final Pose EAST = POSES.of(118, 96, 0);
    private static final Pose EAST_PUSH = POSES.of(127.5, 96, 0);
    private static final Pose EAST_BACK = POSES.of(121.5, 96, 0);
    private static final Pose EAST_CLEAR = POSES.of(115, 96, 0);
    private static final Pose UNDER_START = POSES.of(80, 99, -90), UNDER_END = POSES.of(80, 52, -90);
    // With the flower intake down it turns here, farther north, as it would hit the hive at UNDER_START
    private static final Pose UNDER_TURN = POSES.of(80, 114, -90);
    private static final Pose PARK = POSES.of(130, 28, 0);
    private static final Pose BESIDE_HIVE = POSES.of(117, 90, 0); // Between the hive and the east flower
    // Parking with the flower intake down turns between these, as it would hit the east wall in the loading zone at 0 degrees
    private static final Pose PARK_TURN = POSES.of(113, 94, 0), PARK_TURNED = POSES.of(118, 60, -90);

    private static final Path NORTH_TO_GARDEN = path(
            line(NORTH, POSES.of(94, 124, 0)).linear(Math.toRadians(90), Math.toRadians(0)), // Turns away from the wall
            curve(POSES.of(94, 124, 0), POSES.of(103, 124, 0), POSES.of(104, 131.5, 0), GARDEN_FRONT).constant(GARDEN));
    private static final Path GARDEN_IN = path(
            line(GARDEN_FRONT, GARDEN_ROW).constant(GARDEN),
            line(GARDEN_ROW, GARDEN).constant(GARDEN));
    private static final Path GARDEN_OUT = line(GARDEN, GARDEN_BACK).constant(GARDEN);
    private static final Path GARDEN_AGAIN = line(GARDEN_BACK, GARDEN).constant(GARDEN);
    private static final Path GARDEN_TO_NORTH_NEAR =
            curve(GARDEN, POSES.of(118, 132, 0), POSES.of(106, 109.5, 0), NORTH_NEAR).constant(GARDEN); // Backward, never turns
    private static final Path NORTH_NEAR_TO_SOUTH = path(
            line(NORTH_NEAR, UNDER_START).linear(Math.toRadians(0), Math.toRadians(-90)),
            line(UNDER_START, UNDER_END).constant(UNDER_END),
            curve(UNDER_END, POSES.of(80, 36, 0), POSES.of(96, 44, 0), SOUTH).tangent());
    private static final Path NORTH_NEAR_TO_SOUTH_DOWN = path( // With the flower intake down
            line(NORTH_NEAR, UNDER_TURN).linear(Math.toRadians(0), Math.toRadians(-90)),
            line(UNDER_TURN, UNDER_END).constant(UNDER_END),
            curve(UNDER_END, POSES.of(80, 36, 0), POSES.of(96, 44, 0), SOUTH).tangent());
    private static final Path SOUTH_IN = line(SOUTH, SOUTH_PUSH).constant(SOUTH);
    private static final Path SOUTH_OUT = line(SOUTH_PUSH, SOUTH_BACK).constant(SOUTH);
    private static final Path SOUTH_AGAIN = line(SOUTH_BACK, SOUTH_PUSH).constant(SOUTH);
    private static final Path SOUTH_TO_NORTH_NEAR = path( // The way back under the hive, with the flower intake down
            line(SOUTH_PUSH, SOUTH_CLEAR).constant(SOUTH),
            curve(SOUTH_CLEAR, POSES.of(96, 44, 0), POSES.of(80, 36, 0), UNDER_END).reverseTangent(),
            line(UNDER_END, UNDER_TURN).constant(UNDER_END),
            line(UNDER_TURN, NORTH_NEAR).linear(Math.toRadians(-90), Math.toRadians(0)));
    private static final Path SOUTH_TO_EAST = path(
            line(SOUTH_PUSH, SOUTH_CLEAR).constant(SOUTH),
            curve(SOUTH_CLEAR, POSES.of(96, 38, 0), POSES.of(115, 34, 0), POSES.of(114, 68, 0)).reverseTangent(),
            line(POSES.of(114, 68, 0), EAST).linear(Math.toRadians(-88), Math.toRadians(0)));
    private static final Path NORTH_NEAR_TO_EAST = curve(NORTH_NEAR, POSES.of(106, 109.5, 0), EAST).constant(EAST);
    private static final Path EAST_IN = line(EAST, EAST_PUSH).constant(EAST);
    private static final Path EAST_OUT = line(EAST_PUSH, EAST_BACK).constant(EAST);
    private static final Path EAST_AGAIN = line(EAST_BACK, EAST_PUSH).constant(EAST);
    private static final Path EAST_TO_NORTH_NEAR = path(
            line(EAST_PUSH, EAST_CLEAR).constant(EAST),
            curve(EAST_CLEAR, POSES.of(106, 109.5, 0), NORTH_NEAR).constant(EAST)); // Never turns

    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private Follower follower;
    private Robot robot;
    private State state;
    private GameState shotState; // Which target was up when the shot started
    private final ElapsedTime pushTimer = new ElapsedTime();
    private double pushSeconds; // How long the current push or back-off takes
    private boolean pushing;
    private boolean flowerDown; // From the first flower on
    private boolean secondFlower; // Whether it has left the first flower
    private final ElapsedTime flowerTimer = new ElapsedTime(); // Time since lowering it
    private boolean underHive; // On the way under the hive, until it is out again
    private boolean goingSouth; // Which way it goes under the hive

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(NORTH);
        robot = new Robot(hardwareMap, telemetry, follower, "Blue", 180, 4, true);
        robot.setGameState(GameState.BLUE_NORTH);
        robot.setVelocityByDistance(true);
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
        shoot(State.PRELOADS);
    }

    @Override
    public void loop() {
        robot.update();

        double y = follower.pose().y();
        // In the north it also has to turn first, or the turret would go the long way around and the flower intake could hit
        // the hive when it parks from there
        boolean turned = Math.cos(follower.pose().heading()) > 0.9;
        if (underHive && (goingSouth ? y < UNDER_SOUTH_END : y > UNDER_NORTH_END && turned)) {
            underHive = false;
            robot.setTracking(true);
        }
        // Never turns to the parking zone under the hive, as its side is in the way
        if (state != State.PARK && !underHive && autoTimer.seconds() > PARKED_BY - getParkSeconds()) park();

        boolean southUp = robot.getGameState() == GameState.BLUE_SOUTH;
        boolean tipped = robot.getGameState() != shotState;
        boolean arrived = !follower.following();
        switch (state) {
            case PRELOADS:
                if (tipped || !robot.isShooting()) { // The tip is checked after the garden
                    robot.stop(); // Keeps any balls that are left
                    drive(NORTH_TO_GARDEN, State.TO_GARDEN);
                }
                break;

            case TO_GARDEN:
                robot.intake();
                if (arrived) startCollecting(GARDEN_IN, GARDEN_SPEED, State.GARDEN);
                break;

            case GARDEN:
                robot.intake();
                if (robot.isFull() || stateTimer.seconds() > GARDEN_SECONDS) {
                    robot.rejectBalls();
                    robot.preShoot();
                    drive(GARDEN_TO_NORTH_NEAR, State.CHECK_HIVE);
                } else {
                    pushAgain(GARDEN_OUT, GARDEN_AGAIN);
                }
                break;

            case CHECK_HIVE:
                if (!arrived) {
                    stateTimer.reset();
                } else if (southUp) {
                    goUnder(NORTH_NEAR_TO_SOUTH, true, State.TO_SOUTH);
                } else if (robot.seesHiveState() || stateTimer.seconds() > CHECK_SECONDS) {
                    if (robot.getSeenBalls() > 0) shoot(State.NORTH_VOLLEY);
                    else goToEastFlower(NORTH_NEAR_TO_EAST);
                }
                break;

            case NORTH_VOLLEY:
                if (tipped) {
                    robot.stop();
                    goUnder(NORTH_NEAR_TO_SOUTH, true, State.TO_SOUTH);
                } else if (!robot.isShooting()) {
                    setState(State.NORTH_TIP);
                }
                break;

            case NORTH_TIP: // Stays, because a tip can only be seen from where the tags are visible
                if (tipped) goUnder(NORTH_NEAR_TO_SOUTH, true, State.TO_SOUTH);
                else if (stateTimer.seconds() > TIP_SECONDS) goToEastFlower(NORTH_NEAR_TO_EAST);
                break;

            case TO_SOUTH:
                if (!arrived) break;
                if (robot.getSeenBalls() > 0) {
                    shoot(State.SOUTH_VOLLEY);
                    robot.preShoot(); // Keeps the wheel running after the shot, for the balls of the flower
                } else {
                    lowerFlower();
                    if (isFlowerIntakeDown()) startCollecting(SOUTH_IN, FLOWER_SPEED, State.SOUTH_FLOWER);
                }
                break;

            case SOUTH_VOLLEY: // Stands still until the shot is over
                lowerFlower();
                if (tipped) robot.stop();
                if (!robot.isShooting() && isFlowerIntakeDown()) startCollecting(SOUTH_IN, FLOWER_SPEED, State.SOUTH_FLOWER);
                break;

            case SOUTH_FLOWER:
                if (southUp) {
                    if (!robot.isShooting()) robot.shootWhileCollecting(); // Only shoots while it stands still
                } else {
                    if (robot.isShooting()) { // Tipped, so it collects for the north from now on
                        robot.stop();
                        stateTimer.reset();
                    }
                    robot.intake();
                }
                if (!leaveSouthFlower(southUp)) pushAgain(SOUTH_OUT, SOUTH_AGAIN);
                break;

            case TO_EAST_FLOWER:
                robot.intake();
                if (y > 72) lowerFlower();
                if (arrived && isFlowerIntakeDown()) startCollecting(EAST_IN, FLOWER_SPEED, State.EAST_FLOWER);
                break;

            case EAST_FLOWER:
                robot.intake();
                if (robot.isFull() || stateTimer.seconds() > getFlowerSeconds() || autoTimer.seconds() > LAST_EAST_TO_NORTH) {
                    secondFlower = true;
                    robot.rejectBalls();
                    robot.preShoot();
                    drive(EAST_TO_NORTH_NEAR, State.TO_LAST_SHOT);
                } else {
                    pushAgain(EAST_OUT, EAST_AGAIN);
                }
                break;

            case TO_LAST_SHOT:
                if (!arrived) break;
                if (robot.getSeenBalls() == 0) park();
                else if (y < 72 || !southUp) shoot(State.LAST_VOLLEY);
                else if (autoTimer.seconds() < LAST_NORTH_TO_SOUTH) goUnder(NORTH_NEAR_TO_SOUTH_DOWN, true, State.TO_LAST_SHOT);
                else park();
                break;

            case LAST_VOLLEY:
                if (tipped || !robot.isShooting()) park();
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

    private void shoot(State next) {
        shotState = robot.getGameState();
        robot.shoot("Auto");
        setState(next);
    }

    private void drive(Path path, State next) {
        setSpeed(DRIVE_SPEED);
        follower.follow(path);
        setState(next);
    }

    private void goToEastFlower(Path path) {
        robot.stopPreShoot();
        drive(path, State.TO_EAST_FLOWER);
    }

    /** Goes under the hive. Holds the turret on the way, which would have to turn all around to follow a target right above it. */
    private void goUnder(Path path, boolean south, State next) {
        underHive = true;
        goingSouth = south;
        robot.setTracking(false);
        drive(path, next);
    }

    /** Leaves if it is done and can still shoot somewhere else. Otherwise it stays, and shoots if the south is up. */
    private boolean leaveSouthFlower(boolean southUp) {
        double time = autoTimer.seconds();
        boolean full = !southUp && robot.isFull();
        // The last chance to shoot the balls it has at the north
        boolean lastChance = !southUp && time > LAST_SOUTH_TO_NORTH - 0.3 && robot.getSeenBalls() > 0;
        if (!full && !lastChance && stateTimer.seconds() < getFlowerSeconds()) return false;
        boolean toEast = !full && time < LAST_SOUTH_TO_EAST;
        if (!toEast && (southUp || time > LAST_SOUTH_TO_NORTH)) return false;

        robot.stop();
        secondFlower = true;
        robot.rejectBalls();
        if (toEast) {
            goToEastFlower(SOUTH_TO_EAST);
        } else {
            goUnder(SOUTH_TO_NORTH_NEAR, false, State.TO_LAST_SHOT);
            robot.preShoot();
        }
        return true;
    }

    private void startCollecting(Path in, double speed, State next) {
        setSpeed(speed);
        follower.follow(in);
        pushing = true;
        pushSeconds = FIRST_PUSH_SECONDS;
        pushTimer.reset();
        setState(next);
    }

    /** Switches between pushing in and backing off, to loosen balls that are stuck. */
    private void pushAgain(Path back, Path in) {
        if (pushTimer.seconds() < pushSeconds) return;
        pushing = !pushing;
        follower.follow(pushing ? in : back);
        pushSeconds = pushing ? PUSH_SECONDS : BACK_SECONDS;
        pushTimer.reset();
    }

    private double getFlowerSeconds() {
        return secondFlower ? SECOND_FLOWER_SECONDS : FIRST_FLOWER_SECONDS;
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

    /** How long parking takes from here, on the safe side. */
    private double getParkSeconds() {
        Pose pose = follower.pose();
        double way = pose.y() > BESIDE_HIVE.y() ? distance(pose, BESIDE_HIVE) + distance(BESIDE_HIVE, PARK) : distance(pose, PARK);
        if (flowerDown && !isOutOfFlower(pose)) way += 12; // Has to back out first
        double turn = flowerDown && pose.y() > BESIDE_HIVE.y() && pose.x() > 105 ? PARK_TURN_SECONDS : 0;
        return way / PARK_SPEED + PARK_EXTRA_SECONDS + turn;
    }

    private static double distance(Pose a, Pose b) {
        return Math.hypot(a.x() - b.x(), a.y() - b.y());
    }

    /** Works from anywhere on the ways above. Only turns if the flower intake is down, to keep it off the east wall. */
    private void park() {
        robot.end(); // Nothing is shot after this, so the turret can turn to the back on the way
        setSpeed(DRIVE_SPEED);
        Pose pose = follower.pose();
        Path out = null; // Straight back out of a flower first
        if (flowerDown && !isOutOfFlower(pose)) {
            Pose clear = pose.y() > 72 ? EAST_CLEAR : SOUTH_CLEAR;
            out = line(pose, clear).constant(pose);
            pose = POSES.of(clear.x(), clear.y(), Math.toDegrees(pose.heading()));
        }
        Path toPark;
        if (flowerDown) toPark = getParkPathDown(pose);
        else if (pose.y() < BESIDE_HIVE.y()) toPark = line(pose, PARK).constant(pose);
        else if (pose.x() < 105) toPark = curve(pose, POSES.of(117, 116, 0), POSES.of(117, 72, 0), PARK).constant(pose); // Around the hive
        else toPark = curve(pose, BESIDE_HIVE, POSES.of(BESIDE_HIVE.x(), 60, 0), PARK).constant(pose);
        follower.follow(out == null ? toPark : path(out, toPark));
        setState(State.PARK);
    }

    /** The way to park with the flower intake down, facing south in the end. Turns only beside or south of the hive. */
    private static Path getParkPathDown(Pose pose) {
        double heading = pose.heading();
        double south = heading + Math.IEEEremainder(Math.toRadians(-90) - heading, 2 * Math.PI); // The short way around
        if (pose.y() < BESIDE_HIVE.y()) return line(pose, PARK).linear(heading, south);
        if (pose.x() < 105 && Math.cos(heading) > 0.9) { // From NORTH_NEAR: around the hive, driving forward all the way
            return curve(pose, POSES.of(116, pose.y(), 0), POSES.of(116, 85, 0), POSES.of(116, 50, 0), POSES.of(130, 52, 0), PARK).tangent();
        }
        return path(line(pose, PARK_TURN).constant(pose),
                line(PARK_TURN, PARK_TURNED).linear(heading, south),
                curve(PARK_TURNED, POSES.of(119, 42, 0), PARK).constant(PARK_TURNED));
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
