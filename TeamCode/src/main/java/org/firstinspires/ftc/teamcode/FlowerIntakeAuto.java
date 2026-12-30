package org.firstinspires.ftc.teamcode;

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
 * Only collects from the south flower: lowers the flower intake, rams the flower, waits, backs far out, then drives most of
 * the way back in and stays there with the intake on. Does not shoot or park.
 * Before init, place the robot at START, facing the flower, with the turret facing the back of the robot (180 degrees).
 */
@Autonomous(name = "Flower Intake Only", group = "Auto")
public class FlowerIntakeAuto extends OpMode {
    private enum State { LOWER, RAM, BACK_OUT, RETURN }

    private static final double LOWER_SECONDS = 0.5;
    private static final double DRIVE_IN_SECONDS = 0.65, WAIT_SECONDS = 1.5;
    private static final double BACK_INCHES = 8; // From where the flower stopped the robot
    private static final double RETURN_INCHES = 5; // Forward again. Less than BACK_INCHES, so that it does not go fully in
    private static final double BACK_SECONDS = 2.5; // At most, usually it is there earlier
    private static final double RAM_SPEED = 0.62, BACK_SPEED = 0.6; // Compared to other driving

    private static final PoseFactory POSES = PoseFactory.degrees();
    private static final Pose START = POSES.of(96, 24, -90);
    private static final Pose PUSHED = POSES.of(96, 14.5, -90); // The flower stops the robot before this, at about y = 18
    private static final Path RAM = line(START, PUSHED).constant(START);

    private final ElapsedTime stateTimer = new ElapsedTime();
    private Follower follower;
    private Robot robot;
    private State state;
    private double stopY; // Where the flower stopped the robot

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(START);
        robot = new Robot(hardwareMap, telemetry, follower, "Blue", 180, 0, true);
        robot.setTracking(false); // The turret stays at the back
    }

    @Override
    public void start() {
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
                if (stateTimer.seconds() > LOWER_SECONDS) drive(RAM, RAM_SPEED, State.RAM);
                break;
            case RAM:
                if (stateTimer.seconds() > DRIVE_IN_SECONDS + WAIT_SECONDS) {
                    stopY = follower.pose().y();
                    drive(lineTo(stopY + BACK_INCHES), BACK_SPEED, State.BACK_OUT);
                }
                break;
            case BACK_OUT:
                if (!follower.following() || stateTimer.seconds() > BACK_SECONDS) {
                    drive(lineTo(stopY + BACK_INCHES - RETURN_INCHES), RAM_SPEED, State.RETURN);
                }
                break;
            case RETURN: // Stays until the end
                break;
        }

        telemetry.addData("State", state);
        telemetry.addData("Balls", robot.getSeenBalls());
        telemetry.addData("Pose", follower.pose());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (robot == null) return;
        robot.end();
        robot.close();
    }

    /** Straight from here to this y, facing the flower. */
    private Path lineTo(double y) {
        return line(follower.pose(), new Pose(START.x(), y, START.heading())).constant(START);
    }

    private void drive(Path path, double speed, State next) {
        ((BufferedMecanum) follower.drivetrain).setAutoSpeed(speed);
        follower.follow(path);
        setState(next);
    }


    private void setState(State newState) {
        state = newState;
        stateTimer.reset();
        robot.logEvent(newState.toString());
    }
}
