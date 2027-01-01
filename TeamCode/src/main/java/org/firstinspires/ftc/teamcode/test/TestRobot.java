package org.firstinspires.ftc.teamcode.test;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.FlowerIntake;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.shooter.Shooter;
import org.firstinspires.ftc.teamcode.shooter.ShooterConfig;


/**
 * Drives every part by hand, without Robot. Turn on: A intake with a slow feeder, X flywheel, right trigger feeder, left bumper
 * feeder backward. Turn off: B intake and feeder, Y flywheel, left trigger feeder. Dpad left and right: flower intake up and
 * down. Dpad up and down: flywheel faster and slower.
 */
@TeleOp(name = "Test Robot TeleOp")
public class TestRobot extends OpMode {
    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private FlowerIntake flower;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, Math.toRadians(90)));
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap, telemetry, follower, 180, ShooterConfig.TARGET_VELOCITY, false);
        flower = new FlowerIntake(hardwareMap);
        shooter.setTarget(new double[]{-30, -24});
        shooter.setMode("Track");
    }

    @Override
    public void init_loop() {
        follower.update();
    }

    @Override
    public void loop() {
        follower.manual(-gamepad1.right_stick_y * 0.8, -gamepad1.right_stick_x * 0.8, -gamepad1.left_stick_x * 0.9);
        follower.update();
        shooter.track();

        updateIntakeAndShooter();
        updateFlower();
        updateVelocity();
        shooter.updateShooter();
        intake.update();

        showTelemetry();
    }

    private void updateIntakeAndShooter() {
        if (gamepad1.a) {
            intake.setOn(true);
            shooter.setFeederPower(ShooterConfig.LOAD_FEEDER_POWER); // Low, to only move a ball into the slot
        } else if (gamepad1.b) {
            intake.setOn(false);
            shooter.setFeederPower(0);
        } else if (gamepad1.x) {
            shooter.setShooterVelocity(ShooterConfig.TARGET_VELOCITY);
        } else if (gamepad1.y) {
            shooter.turnShooterOff();
        } else if (gamepad1.right_trigger_pressed) {
            shooter.setFeederPower(ShooterConfig.FEEDER_POWER);
        } else if (gamepad1.left_trigger_pressed) {
            shooter.setFeederPower(0);
        } else if (gamepad1.leftBumperWasPressed()) {
            shooter.setFeederPower(-0.8);
        }
    }

    private void updateFlower() {
        if (gamepad1.dpad_left) flower.flowerUp();
        else if (gamepad1.dpad_right) flower.flowerDown();
    }

    private void updateVelocity() {
        if (gamepad1.dpad_up) shooter.setShooterVelocity(shooter.getShooterVelocity() + 50);
        else if (gamepad1.dpad_down) shooter.setShooterVelocity(shooter.getShooterVelocity() - 50);
    }

    private void showTelemetry() {
        intake.testSensors(telemetry);
        telemetry.addData("Ball Count", intake.getBallCount());
        telemetry.addData("Intake Full", intake.isFull());
        telemetry.addData("Turret Tics (Raw)", shooter.getEncoderPosTicsRaw());
        telemetry.addData("Turret Tics (After Gear Ratio)", shooter.getEncoderPosTics());
        telemetry.addData("Turret Angle (Rad)", "%.2f", shooter.getUnbiasedPosRad());
        telemetry.addData("ShooterVelocity: ", shooter.getShooterVelocity());
        telemetry.update();
    }
}
