package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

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
 * For a partner that tips the hive from the north. Lines up with the south flower, lowers the flower intake and waits there
 * until the camera sees the tags of the south cell, so until it is up. Two seconds later it fires the four preloads, drives into the
 * flower, and shoots what it collects until it is time to park, as in BlueNorthAuto. If the hive never tips, it keeps the
 * preloads and parks in the blue loading zone.
 * Before init, place the robot at START: the intake against the south wall, its west side on the seam between the third and
 * the fourth tile from the west (the middle of the field), and the turret facing the back of the robot (180 degrees).
 */
@Autonomous(name = "Blue South Auto", group = "Auto")
public class BlueSouthAuto extends OpMode {
    private enum State { LINE_UP, WAIT_FOR_TIP, SHOOT, COLLECT, PARK }

    // At the flower, the same as in BlueNorthAuto: rams it once, waits, backs far out, then drives most of the way back in
    // and stays. It shoots only from then on.
    private static final double DRIVE_IN_SECONDS = 0.65, WAIT_SECONDS = 1.5;
    private static final double BACK_SECONDS = 1.2; // At most, usually it is there earlier
    private static final double BACK_INCHES = 8; // From where the flower stopped the robot
    private static final double RETURN_INCHES = 5; // Forward again. Less than BACK_INCHES, so that it does not go fully in
    private static final double BACK_SPEED = 0.6, RAM_SPEED = 0.62; // Compared to other driving
    private static final double FLOWER_DOWN_SECONDS = 0.5; // Until the flower intake is really down
    private static final double SOUTH_FLOWER_OUT = 27; // It is out of the flower from this y on
    private static final double TIP_WAIT_SECONDS = 2; // From seeing the south cell up until it shoots
    private static final double PARK_SECONDS = 27.7; // When to drop everything and park, seconds after the start

    // Field coordinates in inches and degrees. The front faces the south wall (y = 0) all the time.
    private static final PoseFactory POSES = PoseFactory.degrees();
    private static final Pose START = POSES.of(72 + Robot.SIDE, 10.5, -90); // Its west side is at x = 72
    // The rest is as in BlueNorthAuto. SOUTH is right in front of the flower, with room to lower the flower intake. It waits
    // and fires the preloads there. Keep y at 36 or less, or the camera can't tell whether the hive has tipped.
    private static final Pose SOUTH = POSES.of(96, 25, -90);
    private static final Pose SOUTH_FLOWER_PUSH = POSES.of(96, 14.5, -90);
    private static final Pose IN_SOUTH_FLOWER = POSES.of(96, 17, -90);
    private static final Pose PARK = POSES.of(130, 28, -90);

    // Backs off the wall first, as the flower is in the way on the straight line
    private static final Path LINE_UP = curve(START, POSES.of(START.x(), SOUTH.y(), 0), SOUTH).constant(SOUTH);
    private static final Path PUSH = line(SOUTH, SOUTH_FLOWER_PUSH).constant(SOUTH);

    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime ramTimer = new ElapsedTime();
    private final ElapsedTime flowerTimer = new ElapsedTime(); // Time since lowering the flower intake
    private Follower follower;
    private Robot robot;
    private State state;
    private boolean southUp = false; // Whether the camera has seen the south cell up
    private boolean tipSeen = false; // Whether it was ever up
    private final ElapsedTime tipTimer = new ElapsedTime(); // Time since it was first seen up
    private boolean flowerDown = false; // It then stays down until the end
    private boolean pushing;
    private int rams; // How often it has driven into the flower
    private double stoppedY; // Where the flower stopped the robot

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(START);
        robot = new Robot(hardwareMap, telemetry, follower, "Blue", 180, 4, true);
        // Not up yet, but it is the only target of this auto, so the turret and the wheel get ready for it.
        // Whether it is up is only decided by the camera, see southUp.
        robot.setGameState(GameState.BLUE_SOUTH);
        robot.setVelocityByDistance(true);
        robot.expectTagsAt(SOUTH);
        robot.expectTagsAt(IN_SOUTH_FLOWER);
    }

    /** Check this before start: without the camera, it can't see the tip and never shoots. */
    @Override
    public void init_loop() {
        follower.update();
        robot.checkCamera();
        telemetry.addData("Camera", robot.isCameraConnected() ? "connected" : "NOT CONNECTED, check its USB cable");
        telemetry.addData("Tags", robot.getVisibleTags()); // None while the north is up
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.reset();
        robot.flowerUp();
        robot.preShoot(); // Ready before the tip
        follower.follow(LINE_UP);
        setState(State.LINE_UP);
    }

    @Override
    public void loop() {
        robot.update();

        if (robot.seesHiveState()) southUp = robot.getGameState() == GameState.BLUE_SOUTH;
        if (southUp && !tipSeen) {
            tipSeen = true;
            tipTimer.reset();
            robot.logEvent("SOUTH UP");
        }
        if (state != State.PARK && autoTimer.seconds() > PARK_SECONDS) park();

        switch (state) {
            case LINE_UP:
                if (follower.following()) break;
                flowerDown = true; // Only here, as it would hit the flower from the side
                flowerTimer.reset();
                robot.flowerDown();
                setState(State.WAIT_FOR_TIP);
                break;

            case WAIT_FOR_TIP:
                if (southUp && tipTimer.seconds() > TIP_WAIT_SECONDS) {
                    robot.shoot("Auto");
                    setState(State.SHOOT);
                }
                break;

            case SHOOT: // Always finishes the preloads, as the camera may lose the tags for a moment
                if ((!robot.isShooting() || robot.isShotEmpty()) && flowerTimer.seconds() > FLOWER_DOWN_SECONDS) {
                    if (robot.isShooting()) robot.stop();
                    robot.preShoot(); // Ready for the balls from the flower
                    startCollecting();
                }
                break;

            case COLLECT:
                if (southUp && rams >= 2) {
                    if (!robot.isShooting()) robot.shootWhileCollecting();
                } else {
                    if (robot.isShooting()) robot.stop(); // Tipped back, so the balls would miss
                    robot.intake();
                }
                if (pushing ? rams < 2 && ramTimer.seconds() > DRIVE_IN_SECONDS + WAIT_SECONDS
                        : !follower.following() || ramTimer.seconds() > BACK_SECONDS) ram();
                break;

            case PARK:
                break;
        }

        // Marks the real time of a tip in the log, to compare with the detected one. Changes nothing else.
        if (gamepad1.aWasPressed()) robot.logEvent("REAL TIP (button)");

        telemetry.addData("State", state);
        telemetry.addData("South side up", southUp);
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

    /** Starts with a push into the flower. */
    private void startCollecting() {
        setSpeed(RAM_SPEED);
        follower.follow(PUSH);
        rams = 1;
        pushing = true;
        ramTimer.reset();
        setState(State.COLLECT);
    }

    /** Backs out of the flower after the ram, and then goes back in, but not fully. */
    private void ram() {
        pushing = !pushing;
        if (pushing) rams++;
        setSpeed(pushing ? RAM_SPEED : BACK_SPEED);
        if (!pushing) stoppedY = follower.pose().y();
        Pose target = new Pose(SOUTH.x(), stoppedY + (pushing ? BACK_INCHES - RETURN_INCHES : BACK_INCHES), SOUTH.heading());
        follower.follow(line(follower.pose(), target).constant(target));
        ramTimer.reset();
    }

    /** Never turns. Leaves the flower intake as it is. */
    private void park() {
        robot.end(); // Nothing is shot after this, so the turret can turn to the back on the way
        setSpeed(1);
        Pose pose = follower.pose();
        if (flowerDown && pose.y() < SOUTH_FLOWER_OUT) { // Curves out of the flower without stopping
            follower.follow(curve(pose, POSES.of(96, 34, 0), POSES.of(104, 30, 0), PARK).constant(PARK));
        } else {
            follower.follow(line(pose, PARK).constant(PARK));
        }
        setState(State.PARK);
    }

    private void setSpeed(double speed) {
        ((BufferedMecanum) follower.drivetrain).setAutoSpeed(speed);
    }

    private void setState(State newState) {
        state = newState;
        robot.logEvent(newState.toString());
    }
}
