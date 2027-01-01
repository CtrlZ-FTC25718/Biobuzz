package org.firstinspires.ftc.teamcode.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.shooter.Shooter;
import org.firstinspires.ftc.teamcode.shooter.ShooterConfig;


/**
 * For tuning the wheel velocity: X shoots for 4 s with the velocity for the distance to the target, see
 * {@link ShooterConfig#getVelocity}, and the bumpers change the bias that is added to it by 10. A and B turn the intake
 * on and off, Y stops the flywheel, and the triggers turn the feeder on and off.
 */
@TeleOp(name = "Shooter Power")
public class ShooterPowerTesting extends OpMode {
    private static final FtcDashboard dash = FtcDashboard.getInstance();
    private static final double TARGET_X = -32, TARGET_Y = 44; // From where the robot starts, facing -90 degrees

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private double holdAngle = 0; // Degrees. Has no effect while the turret tracks
    private final double nominalVelocity = ShooterConfig.TARGET_VELOCITY;
    private double bias = 0;
    private boolean slotFilled = false; // Whether a ball has stopped the feeder since the last shot

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, Math.toRadians(-90)));
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap, telemetry, follower, 180, nominalVelocity, false);
        shooter.setTarget(new double[]{TARGET_X, TARGET_Y});
        shooter.setMode("Track");
        shooter.setHold(0);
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

        readButtons();
        shooter.setBallsSeen(intake.getBallCount() > 0);
        shooter.updateShooter();
        intake.setBackingUp(shooter.isBackingUp());
        intake.update();
        stopFeederAtSlot1();

        showTelemetry();
    }

    private void readButtons() {
        if (gamepad1.a) {
            intake.setOn(true);
            shooter.setFeederPower(ShooterConfig.LOAD_FEEDER_POWER); // Low, to only move a ball into the slot
        } else if (gamepad1.b) {
            intake.setOn(false);
            shooter.setFeederPower(0);
        } else if (gamepad1.x) {
            shooter.startFire(getVelocity() - nominalVelocity + bias, 4);
        } else if (gamepad1.y) {
            shooter.turnShooterOff();
        } else if (gamepad1.right_trigger_pressed) {
            shooter.setFeederPower(ShooterConfig.FEEDER_POWER);
        } else if (gamepad1.left_trigger_pressed) {
            shooter.setFeederPower(0);
        } else if (gamepad1.dpad_left) {
            shooter.setHold(--holdAngle);
        } else if (gamepad1.dpad_right) {
            shooter.setHold(++holdAngle);
        } else if (gamepad1.leftBumperWasPressed()) {
            bias -= 10;
        } else if (gamepad1.rightBumperWasPressed()) {
            bias += 10;
        }
    }

    private double getDistance() {
        Pose pose = follower.pose();
        return Math.hypot(TARGET_X - pose.x(), TARGET_Y - pose.y());
    }

    private double getVelocity() {
        return ShooterConfig.getVelocity(getDistance(), shooter.getState());
    }

    private void stopFeederAtSlot1() {
        if (intake.isBackOn() && intake.readSlot1() && !slotFilled) {
            shooter.setFeederPower(0);
            slotFilled = true;
        } else if (shooter.isNearShotEnd()) {
            slotFilled = false;
        }
    }

    private void showTelemetry() {
        telemetry.addData("Battery Voltage", shooter.getVoltage());
        telemetry.addData("Distance", getDistance());
        telemetry.addData("Velocity for it", getVelocity());
        telemetry.addData("Shooter Bias", bias);
        telemetry.addData("Relative shooter Angle", shooter.getState());
        telemetry.addData("Shooter Angular Velocity", shooter.getShooterVelocity());
        intake.testSensors(telemetry);
        telemetry.addData("Ball Count", intake.getBallCount());
        telemetry.addData("Intake Full", intake.isFull());
        telemetry.update();

        TelemetryPacket packet = new TelemetryPacket(false);
        packet.put("Shooter Velocity State", shooter.getShooterVelocity());
        dash.sendTelemetryPacket(packet);
    }
}
