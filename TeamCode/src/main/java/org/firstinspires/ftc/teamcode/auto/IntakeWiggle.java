package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Robot;

/**
 * In the first seconds after INIT of an auto: if the sensors see some balls but not all four, it runs the intake in and out until
 * they do, as a ball can lie between two sensors. After that the robot stays motionless, as rule G304.H says. Press INIT again for
 * another try.
 *
 * <p>It never fires a ball, as the wheel is off and the feeder stops when a ball is in the first slot.
 */
class IntakeWiggle {
    private static final double WAIT_SECONDS = 1.5; // Without a change of the sensors before it starts, for loading by hand
    private static final double IN_SECONDS = 0.4, OUT_SECONDS = 0.2; // In for longer, so that no ball leaves
    private static final double INIT_SECONDS = 15; // Never moves later than this after INIT

    private final Robot robot;
    private final ElapsedTime initTimer = new ElapsedTime(); // Time since INIT
    private final ElapsedTime timer = new ElapsedTime(); // Time since it started to move
    private boolean running = false;

    IntakeWiggle(Robot robot) {
        this.robot = robot;
    }

    /** Call in init_loop(), after the ball sensors were read. */
    void update() {
        boolean needed = robot.getSeenBalls() > 0 && !robot.isFull() && canMove();
        if (!running) {
            if (needed && robot.intake.isSettled(WAIT_SECONDS)) start();
            return;
        }
        if (!needed) {
            stop();
            return;
        }
        boolean in = timer.seconds() % (IN_SECONDS + OUT_SECONDS) < IN_SECONDS;
        robot.wiggleIntake(in ? 1 : -1);
    }

    private void start() {
        running = true;
        timer.reset();
    }

    /** Also call this when the auto starts. */
    void stop() {
        if (running) robot.wiggleIntake(0);
        running = false;
    }

    /** Whether it can still move the balls. After that the robot is motionless until the start. */
    boolean canMove() {
        return initTimer.seconds() < INIT_SECONDS;
    }
}
