package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Only collects from the south flower, like the other autos (see {@link FlowerRam}) but without shooting or parking: LOWER the flower
 * intake, then COLLECT until the end.
 * Before init, place the robot at START, facing the flower, with the turret facing the back of the robot (180 degrees).
 */
@Autonomous(name = "Flower Intake Only", group = "Test")
public class FlowerIntakeAuto extends AutoOpMode {
    private enum State { LOWER, COLLECT }

    private static final double LOWER_SECONDS = 0.5;
    private static final double BACK_SECONDS = 2.5; // At most, usually it is there earlier
    private static final double RAM_SPEED = 0.62; // Compared to other driving

    private static final Pose START = POSES.of(96, 24, -90);
    private static final Pose PUSHED = POSES.of(96, 14.5, -90); // The flower stops the robot before this, at about y = 18
    private static final Path RAM = line(START, PUSHED).constant(START);

    private FlowerRam flowerRam;
    private State state;

    @Override
    public void init() {
        createRobot(START, "Blue", 0, false);
        robot.setTracking(false); // The turret stays at the back
        flowerRam = new FlowerRam(robot, RAM_SPEED, BACK_SECONDS);
    }

    @Override
    public void start() {
        super.start();
        follower.hold(START);
        robot.flowerDown();
        robot.intake();
        setState(State.LOWER);
    }

    @Override
    public void loop() {
        robot.update();

        switch (state) {
            case LOWER:
                if (stateTimer.seconds() > LOWER_SECONDS) {
                    flowerRam.start(RAM, START);
                    setState(State.COLLECT);
                }
                break;
            case COLLECT:
                flowerRam.update();
                break;
        }

        telemetry.addData("State", state);
        telemetry.addData("Balls", robot.getSeenBalls());
        telemetry.addData("Pose", follower.pose());
        telemetry.update();
    }

    private void setState(State newState) {
        state = newState;
        stateTimer.reset();
        robot.logEvent(newState.toString());
    }
}
