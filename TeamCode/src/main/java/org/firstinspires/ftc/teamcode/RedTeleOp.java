package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Red alliance driving, on gamepad 1. BlueTeleOp is the same for blue, so changes here also change that one.
 * right stick: forward, backward, strafe. Left stick: turn.
 * Driving slows down before it would touch the sides of the hive (Robot.drive()).
 * Right bumper: intake on or off. Dpad down: flower intake up or down.
 * Dpad up, held: front intake reversed. While full it also reverses by itself, to keep more
 * balls out, and the back intake stops.
 * Dpad right, held: both intakes reversed. Dpad left, held: both intakes and the feeder reversed. Neither during a shot.
 * X: line up in front of the nearest flower. Moving a stick ends it.
 * Left bumper: shoot until the balls are gone. Again: stop shooting. Purple lights mean that the turret and the place
 * are good for a shot, but it shoots from anywhere.
 * Left trigger, held: faster flywheel (ShooterConfig.BOOST_VELOCITY).
 * The flywheel spins up by itself once a ball is in the first slot and the flower intake is up. Y: flywheel on or off by hand.
 * A: turret tracks the hive, or holds at the back of the robot.
 * PS button, between the sticks: tells the robot that it is at the START position below. Drive there first. Also works
 * during init.
 * It starts where the last auto ended, or at START if no auto ended in the last MAX_AUTO_AGE seconds. The telemetry shows
 * which. Before init, the turret must face the back of the robot (180 degrees).
 */
@Config
@TeleOp(name = "Red TeleOp")
public class RedTeleOp extends OpMode {
    // The fixed start: the center of the robot in inches from the south west corner, and where its front points in degrees
    // (0 east, 90 north, 180 west, -90 south). Set here or in FTC Dashboard, then press INIT.
    public static double START_X = 8.625, START_Y = 10.5, START_HEADING = -90;

    public static double MAX_AUTO_AGE = 300; // Seconds. An older position is probably from another match

    private static final double STICK_MOVED = 0.1, TRIGGER_HELD = 0.3;

    private Follower follower;
    private Robot robot;
    private boolean intakeOn = false;
    private boolean flowerDown = false;
    private boolean tracking = true;
    private boolean autoDriving = false; // Driving to a place, or holding it after arriving
    private boolean emptying = false; // Shooting until the balls are gone
    private String message = "";
    private String startedFrom; // For telemetry

    /** The hive to track. BlueTeleOp changes this and getFirstState(). */
    protected String getColor() {
        return "Red";
    }

    /** The side that is up at the start of a match. Used until the camera can tell. */
    protected GameState getFirstState() {
        return GameState.RED_SOUTH;
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        Pose autoEnd = Robot.loadAutoEndPose(MAX_AUTO_AGE);
        if (autoEnd != null) {
            follower.setPose(autoEnd);
            startedFrom = "END OF THE LAST AUTO";
        } else {
            resetToStart();
        }
        robot = new Robot(hardwareMap, telemetry, follower, getColor(), 180, 0, false);
        robot.setGameState(getFirstState());
    }

    @Override
    public void init_loop() {
        if (gamepad1.psWasPressed()) resetToStart();
        follower.update();
        robot.checkCamera();
        robot.showBalls();
        telemetry.addLine("TURRET MUST FACE THE BACK OF THE ROBOT");
        telemetry.addData("Position from", startedFrom);
        Pose pose = follower.pose();
        telemetry.addData("Position", "x %.1f, y %.1f, heading %.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("PS button sets", "x %.1f, y %.1f, heading %.0f", START_X, START_Y, START_HEADING);
        for (int slot = 1; slot <= 4; slot++) {
            telemetry.addData("Light " + slot, robot.intake.hasBall(slot) ? "GREEN, ball" : "RED, no ball");
        }
        telemetry.addData("Camera", robot.isCameraConnected() ? "connected" : "NOT CONNECTED, check its USB cable");
        telemetry.addData("Tags", robot.getVisibleTags());
        telemetry.update();
    }

    @Override
    public void start() {
        gamepad1.resetEdgeDetection(); // Ignores buttons pressed during init
        robot.flowerUp();
    }

    @Override
    public void loop() {
        updateDriving();
        updateShooting();
        updateFlywheel();
        updateIntake();

        if (gamepad1.aWasPressed()) {
            tracking = !tracking;
            robot.setTracking(tracking);
        }

        robot.update();

        telemetry.addData("Hive", robot.getGameState());
        telemetry.addData("Turret", "%s, %.0f deg from the back%s", tracking ? "TRACK" : "HOLD", robot.getTurretOffset(), robot.canShoot() ? ", GOOD SHOT" : "");
        telemetry.addData("Flywheel", "%s%s", robot.isShooting() ? "SHOOTING" : robot.isPreShooting() ? "PRESHOOT" : "off", boosting() ? ", BOOST" : "");
        telemetry.addData("Intake", "%s, %d balls", intakeStatus(), robot.getSeenBalls());
        double front = robot.intake.getFrontMotorPower();
        telemetry.addData("Front intake motor", front < 0 ? "REVERSED" : front > 0 ? "forward" : "stopped");
        telemetry.addData("Feeder", robot.shooter.getFeederStatus());
        telemetry.addData("Flower intake", flowerDown ? "DOWN" : "up");
        telemetry.addData("Tags", robot.getVisibleTags());
        telemetry.addData("Position from", startedFrom);
        telemetry.addData("Pose", follower.pose());
        if (robot.isSlowedByHive()) telemetry.addLine("SLOWED BY THE HIVE");
        telemetry.addLine(message);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (robot == null) return;
        robot.end();
        robot.close();
    }

    /** For when the robot stands at the fixed start, as the position is wrong if it was carried or has slipped. */
    private void resetToStart() {
        follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING)));
        startedFrom = "FIXED START";
    }

    private void updateDriving() {
        if (gamepad1.psWasPressed()) {
            resetToStart();
            autoDriving = false; // Its path would start somewhere else now
        }
        if (gamepad1.xWasPressed()) driveTo(FieldRoute.nearestFlower(follower.pose()));

        boolean sticksMoved = Math.abs(gamepad1.right_stick_y) > STICK_MOVED
                || Math.abs(gamepad1.right_stick_x) > STICK_MOVED || Math.abs(gamepad1.left_stick_x) > STICK_MOVED;
        if (sticksMoved) autoDriving = false;
        if (!autoDriving) {
            robot.drive(-gamepad1.right_stick_y * 0.8, -gamepad1.right_stick_x * 0.8, -gamepad1.left_stick_x * 0.9);
        }
    }

    private void driveTo(Pose target) {
        message = "";
        if (FieldRoute.distance(follower.pose(), target) < 1) {
            follower.hold(target);
        } else {
            Path route = FieldRoute.to(follower.pose(), target, robot.getFrontLength());
            if (route == null) {
                message = "Can't drive there from under the hive";
                return;
            }
            follower.follow(route);
        }
        autoDriving = true;
    }

    /** One press shoots until the sensors see no more balls. */
    private void updateShooting() {
        if (gamepad1.leftBumperWasPressed()) {
            message = "";
            if (emptying) {
                emptying = false;
                robot.stop();
            } else {
                emptying = true;
                robot.shoot("TeleOp");
            }
        } else if (emptying && !robot.isShooting()) {
            if (robot.getSeenBalls() > 0) robot.shoot("TeleOp"); // Again if balls are left
            else emptying = false;
        }
    }

    private void updateFlywheel() {
        robot.setBoost(boosting());
        if (gamepad1.yWasPressed() && !robot.isShooting()) {
            if (robot.isPreShooting()) robot.stopPreShoot();
            else robot.preShoot();
        }
    }

    private boolean boosting() {
        return gamepad1.left_trigger > TRIGGER_HELD;
    }

    private void updateIntake() {
        if (gamepad1.rightBumperWasPressed()) intakeOn = !intakeOn;
        if (gamepad1.dpadDownWasPressed()) {
            flowerDown = !flowerDown;
            if (flowerDown) robot.flowerDown();
            else robot.flowerUp();
        }

        if ((gamepad1.dpad_left || gamepad1.dpad_right) && !robot.isShooting()) {
            if (gamepad1.dpad_left) robot.reverseIntakeAndFeeder();
            else robot.reverseIntake();
            return;
        }
        robot.intake.setIntakeBackDirection(1);

        // During a shot, Robot runs the back intake
        if (!robot.isShooting()) {
            if (intakeOn) robot.intake();
            else robot.intake.setIntakeOn(false);
        }
        boolean keepOut = intakeOn && !robot.isShooting() && robot.isFull();
        if (keepOut) robot.intake.setIntakeBackState(false);
        if (gamepad1.dpad_up || keepOut) {
            robot.rejectFrontIntake();
        } else {
            robot.intake.setIntakeFrontDirection(1);
            robot.intake.setIntakeFrontState(intakeOn && !robot.isShooting());
        }
    }

    private String intakeStatus() {
        if (!robot.intake.getIntakeFrontState()) return "off";
        return robot.intake.getIntakeFrontDirection() < 0 ? "REVERSED" : "ON";
    }
}
