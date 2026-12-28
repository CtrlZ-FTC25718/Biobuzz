package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Sample auto that tests the Robot class. Fires the four preloaded balls at the blue south target,
 * then keeps loading at the start and firing again until the target tips.
 * Before init, place the robot at START with the turret facing the back of the robot (180 degrees).
 */
@Autonomous(name = "Blue South Auto", group = "Auto")
public class BlueSouthAuto extends OpMode {
    private enum State { DRIVE_TO_SHOOT, SHOOT, DRIVE_TO_START, LOAD, DONE }

    // Field coordinates in inches and degrees. The front intake faces the south wall (y = 0).
    // This heading also keeps the turret far from the angle where it has to turn all the way round.
    private static final PoseFactory POSES = PoseFactory.degrees();
    private static final Pose START = POSES.of(113.5, 10.5, -90);
    // 50.6 in from the target at (84, 56). In simulation this hits best over the whole range of distances
    // (46 to 54 in) that the 1400 shot may be centred on, and it allows a larger speed error than head-on.
    // Keep y at 30 or less, or tips can no longer be detected.
    private static final Pose SHOOT = POSES.of(124, 25, -90);

    private static final Path TO_SHOOT = line(START, SHOOT).constant(SHOOT);
    private static final Path TO_START = line(SHOOT, START).constant(START);

    private static final double END_SECONDS = 29; // Leaves the turret 1 s to turn to the back

    private final ElapsedTime autoTimer = new ElapsedTime();
    private Follower follower;
    private Robot robot;
    private State state;
    private State loggedState;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(START);
        robot = new Robot(hardwareMap, telemetry, follower, "Blue", 180, 4, true);
        robot.setGameState(GameState.BLUE_SOUTH);
    }

    /** Check this before start: without the camera, a tip can't be detected. */
    @Override
    public void init_loop() {
        telemetry.addData("Camera", robot.isCameraConnected() ? "connected" : "NOT CONNECTED, check its USB cable");
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.reset();
        driveToShoot();
    }

    @Override
    public void loop() {
        robot.update();

        // Also ends a shot in progress, as its target is no longer there
        boolean tipped = robot.getGameState() != GameState.BLUE_SOUTH;
        if (state != State.DONE && (tipped || autoTimer.seconds() > END_SECONDS)) {
            robot.end();
            state = State.DONE;
        }

        switch (state) {
            case DRIVE_TO_SHOOT:
                if (!follower.following()) {
                    robot.shoot("Auto");
                    state = State.SHOOT;
                }
                break;

            case SHOOT:
                if (!robot.isShooting()) {
                    follower.follow(TO_START);
                    state = State.DRIVE_TO_START;
                }
                break;

            case DRIVE_TO_START:
                if (!follower.following()) {
                    robot.intake();
                    state = State.LOAD;
                }
                break;

            case LOAD:
                if (robot.isFull()) driveToShoot();
                break;

            case DONE:
                break;
        }

        if (state != loggedState) robot.logEvent(state.toString());
        loggedState = state;
        // Marks the real time of a tip in the log, to compare with the detected one. Changes nothing else.
        if (gamepad1.aWasPressed()) robot.logEvent("REAL TIP (button)");

        telemetry.addData("State", state);
        telemetry.addData("Game state", robot.getGameState());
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

    /** Spins the wheel up on the way. The intake stays on, which settles the balls while driving. */
    private void driveToShoot() {
        robot.preShoot();
        follower.follow(TO_SHOOT);
        state = State.DRIVE_TO_SHOOT;
    }
}
