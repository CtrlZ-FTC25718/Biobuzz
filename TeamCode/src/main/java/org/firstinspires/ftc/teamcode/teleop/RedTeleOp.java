package org.firstinspires.ftc.teamcode.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.FieldRoute;
import org.firstinspires.ftc.teamcode.field.GameState;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot;

/**
 * Red alliance driving, on gamepad 1. {@link BlueTeleOp} is the same for blue, so changes here also change that one.
 * <pre>
 * Driving
 *   Right stick: forward, backward, strafe. Left stick: turn. Slows down before it would touch the sides of the hive.
 *   Right stick, pressed down: hive protection off. Again: on.
 *   X: line up in front of the nearest flower. Moving a stick ends it.
 *   PS button, between the sticks: tells the robot that it is at the START position below. Drive there first. Also during init.
 * Shooting
 *   Left bumper: shoot until the balls are gone. Again: stop. Purple lights mean a good place and turret angle, but it
 *   shoots from anywhere.
 *   Left trigger, held: faster flywheel (ShooterConfig.BOOST_VELOCITY).
 *   Y: flywheel on or off. It also starts by itself once a ball is in the first slot and the flower intake is up.
 *   A: turret tracks the hive, or holds at the back of the robot.
 * Intake
 *   Right bumper: intake on or off. While full, the front one reverses to keep more balls out and the back one stops.
 *   Dpad down: flower intake up or down.
 *   Dpad up, held: front intake reversed. Dpad right, held: both intakes reversed. Dpad left, held: both intakes and the
 *   feeder reversed. The last two not during a shot.
 * </pre>
 * It starts where the last auto ended. The first time that the robot stands still where the camera sees the tags of the hives, the
 * camera corrects the position. Without an auto before it, the robot does not know where it is until then: the turret turns until the
 * camera sees a hive, X does nothing and the hive protection is off. The lights flash red once it is found.
 * The lights blink red and orange for 4 seconds, and the gamepads rumble, if the last auto was for the other alliance (also
 * during init), or if the camera later sees the robot somewhere else than the odometry. Then drive to the START position and
 * press PS.
 * The camera also corrects the aim of the turret all the time. The lights flash blue after a small correction and red after a large
 * one. If the camera sees no tags for 3 seconds where it should, the turret turns from side to side until it finds some.
 * Before init, the turret must face the back of the robot (180 degrees). After the start it first turns counterclockwise to its
 * limit switch, to measure where it really points, and then to the back. Driving works meanwhile, shooting does not.
 */
@Config
@TeleOp(name = "Red TeleOp")
public class RedTeleOp extends OpMode {
    /**
     * The fixed start: the center of the robot in inches from the south west corner, and where its front points in degrees
     * (0 east, 90 north, 180 west, -90 south). Set here or in FTC Dashboard, then press INIT.
     */
    public static double START_X = 8.625, START_Y = 10.5, START_HEADING = -90;

    private static final double STICK_MOVED = 0.1, TRIGGER_HELD = 0.3;

    private Follower follower;
    private Robot robot;
    private String message = "";
    private boolean autoDriving = false; // Driving to a place, or holding it after arriving
    private boolean emptying = false; // Shooting until the balls are gone
    private boolean intakeOn = false;
    private boolean tracking = true;

    /** The hive to track. {@link BlueTeleOp} changes this and getFirstState(). */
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
        robot = new Robot(hardwareMap, telemetry, follower, getColor(), 180, 0, false);
        robot.setGameState(getFirstState());
        robot.findPosition();
    }

    @Override
    public void init_loop() {
        if (gamepad1.psWasPressed()) resetToStart();
        follower.update();
        robot.checkCamera();
        if (robot.isLastAutoOther()) robot.alarm.signal(gamepad1, gamepad2);
        else robot.showBalls();
        showInitTelemetry();
    }

    @Override
    public void start() {
        gamepad1.resetEdgeDetection(); // Ignores buttons pressed during init
        if (robot.isLastAutoOther()) robot.alarm.start();
        robot.flowerUp();
        robot.zeroTurret(); // Not during init, as the robot must not move between auto and TeleOp
    }

    @Override
    public void loop() {
        updateDriving();
        updateShooting();
        updateFlywheel();
        updateIntake();
        updateTurret();
        robot.update();
        robot.alarm.update(gamepad1, gamepad2);
        showTelemetry();
    }

    @Override
    public void stop() {
        if (robot == null) return;
        robot.end();
        robot.close();
    }

    // ---- Driving

    private void updateDriving() {
        if (gamepad1.psWasPressed()) {
            resetToStart();
            autoDriving = false; // Its path would start somewhere else now
        }
        if (gamepad1.rightStickButtonWasPressed()) robot.toggleHiveGuard();
        if (gamepad1.xWasPressed()) driveTo(FieldRoute.nearestFlower(follower.pose()));

        boolean sticksMoved = isMoved(gamepad1.right_stick_y) || isMoved(gamepad1.right_stick_x) || isMoved(gamepad1.left_stick_x);
        if (sticksMoved) autoDriving = false;
        if (!autoDriving) {
            robot.drive(-gamepad1.right_stick_y * 0.8, -gamepad1.right_stick_x * 0.8, -gamepad1.left_stick_x * 0.9);
        }
    }

    /** For when the robot stands at the fixed start, as the position is wrong if it was carried or has slipped. */
    private void resetToStart() {
        robot.setPosition(new Pose(START_X, START_Y, Math.toRadians(START_HEADING)));
    }

    private void driveTo(Pose target) {
        message = "";
        if (robot.isPositionUnknown()) {
            message = "Can't drive there, the position is not known yet";
            return;
        }
        if (Field.getDistance(follower.pose(), target) < 1) {
            follower.hold(target);
            autoDriving = true;
            return;
        }
        Path route = FieldRoute.to(follower.pose(), target, robot.getFrontLength());
        if (route == null) {
            message = "Can't drive there from under the hive";
            return;
        }
        follower.follow(route);
        autoDriving = true;
    }

    private static boolean isMoved(float stick) {
        return Math.abs(stick) > STICK_MOVED;
    }

    // ---- Shooting

    /** One press shoots until the sensors see no more balls. */
    private void updateShooting() {
        if (gamepad1.leftBumperWasPressed() && !robot.isZeroing()) {
            message = "";
            emptying = !emptying;
            if (emptying) robot.shoot();
            else robot.stop();
        } else if (emptying && !robot.isShooting()) {
            if (robot.getSeenBalls() > 0) robot.shoot(); // Again if balls are left
            else emptying = false;
        }
    }

    private void updateFlywheel() {
        robot.setBoost(isBoosting());
        if (gamepad1.yWasPressed() && !robot.isShooting()) {
            if (robot.isPreShooting()) robot.stopPreShoot();
            else robot.preShoot();
        }
    }

    private boolean isBoosting() {
        return gamepad1.left_trigger > TRIGGER_HELD;
    }

    private void updateTurret() {
        if (!gamepad1.aWasPressed()) return;
        tracking = !tracking;
        robot.setTracking(tracking);
    }

    // ---- Intake

    private void updateIntake() {
        if (gamepad1.rightBumperWasPressed()) intakeOn = !intakeOn;
        if (gamepad1.dpadDownWasPressed()) {
            if (robot.isFlowerDown()) robot.flowerUp();
            else robot.flowerDown();
        }

        boolean canReverse = !robot.isShooting();
        if (canReverse && gamepad1.dpad_left) robot.reverseIntakeAndFeeder();
        else if (canReverse && gamepad1.dpad_right) robot.reverseIntake();
        else runIntake();
    }

    /** During a shot, Robot runs the back intake. */
    private void runIntake() {
        boolean takeIn = intakeOn && !robot.isShooting();
        robot.intake.setBackDirection(1);
        if (takeIn) robot.intake();
        else if (!robot.isShooting()) robot.intake.setOn(false);

        boolean keepOut = takeIn && robot.isFull();
        if (keepOut) robot.intake.setBackOn(false);
        if (keepOut || gamepad1.dpad_up) {
            robot.rejectFrontIntake();
        } else {
            robot.intake.setFrontDirection(1);
            robot.intake.setFrontOn(takeIn);
        }
    }

    // ---- Telemetry

    private void showInitTelemetry() {
        showWrongTeleOp();
        telemetry.addLine("TURRET MUST FACE THE BACK OF THE ROBOT");
        telemetry.addData("Position", robot.isPositionUnknown() ? "the camera finds it after the start" : robot.getPositionStatus());
        telemetry.addData("PS button sets", "x %.1f, y %.1f, heading %.0f", START_X, START_Y, START_HEADING);
        for (int slot = 1; slot <= 4; slot++) {
            telemetry.addData("Light " + slot, robot.intake.hasBall(slot) ? "GREEN, ball" : "RED, no ball");
        }
        telemetry.addData("Camera", robot.isCameraConnected() ? "connected" : "NOT CONNECTED, check its USB cable");
        telemetry.addData("Tags", robot.getVisibleTags());
        telemetry.update();
    }

    private void showWrongTeleOp() {
        if (robot.isLastAutoOther()) telemetry.addLine("WRONG TELEOP? This is " + getColor() + ", but the last auto was for the other alliance");
    }

    private void showTelemetry() {
        showWrongTeleOp();
        if (!robot.getPositionError().isEmpty()) {
            telemetry.addLine("POSITION IS OFF by " + robot.getPositionError() + ". Zero it by hand:");
            telemetry.addLine(String.format("  put the robot at x %.1f, y %.1f, heading %.0f and press PS", START_X, START_Y, START_HEADING));
        }
        telemetry.addData("Position", robot.getPositionStatus());
        telemetry.addData("Hive", robot.getGameState());
        telemetry.addData("Turret", "%s, %.0f deg from the back%s", tracking ? "TRACK" : "HOLD", robot.getTurretOffset(), robot.canShoot() ? ", GOOD SHOT" : "");
        telemetry.addData("Turret zero", robot.getZeroStatus());
        telemetry.addData("Aim correction", robot.getAimStatus());
        if (!robot.getClipStatus().isEmpty()) telemetry.addLine(robot.getClipStatus());
        telemetry.addData("Flywheel", "%s%s", getFlywheelStatus(), isBoosting() ? ", BOOST" : "");
        telemetry.addData("Intake", "%s, %d balls", getIntakeStatus(), robot.getSeenBalls());
        telemetry.addData("Front intake motor", getFrontMotorStatus());
        telemetry.addData("Feeder", robot.shooter.getFeederStatus());
        telemetry.addData("Flower intake", robot.isFlowerDown() ? "DOWN" : "up");
        telemetry.addData("Tags", robot.getVisibleTags());
        telemetry.addData("Pose", follower.pose());
        if (!robot.isHiveGuardOn()) telemetry.addLine("HIVE PROTECTION IS OFF. Press the right stick to turn it on");
        if (robot.isSlowedByHive()) telemetry.addLine("SLOWED BY THE HIVE");
        telemetry.addLine(message);
        telemetry.update();
    }

    private String getFlywheelStatus() {
        if (robot.isShooting()) return "SHOOTING";
        return robot.isPreShooting() ? "PRESHOOT" : "off";
    }

    private String getIntakeStatus() {
        if (!robot.intake.isFrontOn()) return "off";
        return robot.intake.getFrontDirection() < 0 ? "REVERSED" : "ON";
    }

    private String getFrontMotorStatus() {
        double power = robot.intake.getFrontMotorPower();
        if (power < 0) return "REVERSED";
        return power > 0 ? "forward" : "stopped";
    }
}
