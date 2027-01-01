package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Robot;

/**
 * Gets the balls out of a flower in the autos: rams it once, waits, backs far out, then drives most of the way back in and
 * stays there. Never turns. Call start() once and then update() in every loop.
 */
class FlowerRam {
    private enum Step { RAM_AND_WAIT, BACK_OUT, STAY }

    private static final double DRIVE_IN_SECONDS = 0.65, WAIT_SECONDS = 1.5;
    private static final double BACK_SECONDS = 1.2; // At most, unless told otherwise. Usually it is there earlier
    private static final double BACK_INCHES = 8; // From where the flower stopped the robot
    private static final double RETURN_INCHES = 5; // Forward again. Less than BACK_INCHES, so that it does not go fully in
    private static final double BACK_SPEED = 0.6; // Compared to other driving

    private final Robot robot;
    private final Follower follower;
    private final double ramSpeed;
    private final double backSeconds;
    private final ElapsedTime stepTimer = new ElapsedTime();
    private Step step;
    private Pose flower;
    private Pose stopped; // Where the flower stopped the robot

    /** @param ramSpeed Compared to other driving */
    FlowerRam(Robot robot, double ramSpeed) {
        this(robot, ramSpeed, BACK_SECONDS);
    }

    /** @param backSeconds The most it may take to back out */
    FlowerRam(Robot robot, double ramSpeed, double backSeconds) {
        this.robot = robot;
        this.follower = robot.follower;
        this.ramSpeed = ramSpeed;
        this.backSeconds = backSeconds;
    }

    /** @param flower In front of the flower and facing it */
    void start(Path wayIn, Pose flower) {
        this.flower = flower;
        drive(wayIn, ramSpeed, Step.RAM_AND_WAIT);
    }

    void update() {
        switch (step) {
            case RAM_AND_WAIT:
                if (stepTimer.seconds() > DRIVE_IN_SECONDS + WAIT_SECONDS) {
                    stopped = follower.pose();
                    drive(lineOut(BACK_INCHES), BACK_SPEED, Step.BACK_OUT);
                }
                break;
            case BACK_OUT:
                if (!follower.following() || stepTimer.seconds() > backSeconds) {
                    drive(lineOut(BACK_INCHES - RETURN_INCHES), ramSpeed, Step.STAY);
                }
                break;
            case STAY:
                break;
        }
    }

    /** Whether it is on the way back in, or there. The autos shoot only from then on. */
    boolean isBackIn() {
        return step == Step.STAY;
    }

    /** Whether it stands in the flower again after backing out. */
    boolean hasReturned() {
        return step == Step.STAY && (!follower.following() || stepTimer.seconds() > DRIVE_IN_SECONDS);
    }

    private void drive(Path path, double speed, Step next) {
        robot.setPathSpeed(speed);
        follower.follow(path);
        stepTimer.reset();
        step = next;
    }

    /** From here to this many inches straight behind where the flower stopped the robot. */
    private Path lineOut(double inches) {
        double heading = flower.heading();
        boolean alongX = Math.abs(Math.cos(heading)) > 0.5; // Flowers face along x or y
        Pose target = alongX ? new Pose(stopped.x() - inches * Math.cos(heading), flower.y(), heading)
                : new Pose(flower.x(), stopped.y() - inches * Math.sin(heading), heading);
        return line(follower.pose(), target).constant(target);
    }
}
