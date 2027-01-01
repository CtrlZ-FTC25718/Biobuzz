package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.shooter.ShooterConfig;

/**
 * For tuning the PIDF gains of the flywheel, without Shooter. It starts with the gains in {@link ShooterConfig}. Copy good
 * ones back there by hand. Shooter has no D gain, so D starts at 0.
 * A: feeder on. X: feeder off. Bumpers: intake on (right) or off (left). Triggers: high velocity up or down. Y: switches
 * between the high and the low velocity. Dpad and stick buttons: gains, by the step size that B changes.
 */
@TeleOp
public class ShooterTuner extends OpMode {
    private static final double LOW_VELOCITY = 1375;
    private static final double[] STEP_SIZES = {10.0, 1.0, 0.1, 0.001, 0.0001};

    private DcMotorEx shooterMotor;
    private DcMotorEx feederMotor;
    private DcMotor intakeFront;
    private DcMotor intakeBack;
    private Intake intake; // Only for its sensors

    private double highVelocity = 1500;
    private double targetVelocity = highVelocity;
    private double P = ShooterConfig.KP, D = 0, F = ShooterConfig.KF;
    private int stepIndex = 1;

    private double feederPower = 0;
    private boolean intakeOn = false;
    private boolean shooting = false;

    @Override
    public void init() {
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        shooterMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooterMotor.setDirection(DcMotorEx.Direction.REVERSE);
        setGains();
        telemetry.addLine("Init complete");

        feederMotor = hardwareMap.get(DcMotorEx.class, "feederMotor");
        feederMotor.setDirection(DcMotorEx.Direction.REVERSE);
        feederMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        intakeFront = getIntakeMotor("intakeMotorFront", DcMotorSimple.Direction.FORWARD);
        intakeBack = getIntakeMotor("intakeMotorBack", DcMotorSimple.Direction.REVERSE);
        intake = new Intake(hardwareMap);
    }

    private DcMotor getIntakeMotor(String name, DcMotorSimple.Direction direction) {
        DcMotor motor = hardwareMap.get(DcMotor.class, name);
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return motor;
    }

    @Override
    public void loop() {
        if (gamepad1.leftTriggerWasPressed()) highVelocity -= 25;
        if (gamepad1.rightTriggerWasPressed()) highVelocity += 25;
        updateShooting();
        if (gamepad1.yWasPressed()) targetVelocity = targetVelocity == highVelocity ? LOW_VELOCITY : highVelocity;
        updateGains();
        updateIntake();

        setGains();
        shooterMotor.setVelocity(targetVelocity);
        double velocity = shooterMotor.getVelocity();
        updateMotors();
        showTelemetry(velocity);
    }

    private void updateShooting() {
        if (gamepad1.aWasPressed()) {
            feederPower = ShooterConfig.FEEDER_POWER;
            shooterMotor.setVelocity(targetVelocity);
            shooting = true;
            updateMotors();
        }
        if (gamepad1.xWasPressed()) {
            feederPower = 0;
            shooting = false;
            updateMotors();
        }
    }

    private void updateGains() {
        if (gamepad1.bWasPressed()) stepIndex = (stepIndex + 1) % STEP_SIZES.length;
        double step = STEP_SIZES[stepIndex];
        if (gamepad1.dpadLeftWasPressed()) F -= step;
        if (gamepad1.dpadRightWasPressed()) F += step;
        if (gamepad1.dpadUpWasPressed()) P += step;
        if (gamepad1.dpadDownWasPressed()) P -= step;
        if (gamepad1.right_stick_button) D += step;
        if (gamepad1.left_stick_button) D -= step;
    }

    private void updateIntake() {
        if (gamepad1.rightBumperWasPressed()) setIntake(true);
        if (gamepad1.leftBumperWasPressed()) setIntake(false);

        if (intakeOn && intake.readSlot1()) feederPower = 0;
        else if (shooting) feederPower = ShooterConfig.FEEDER_POWER;
    }

    private void setIntake(boolean on) {
        intakeFront.setPower(on ? 1 : 0);
        intakeBack.setPower(on ? 1 : 0);
        feederPower = on ? ShooterConfig.LOAD_FEEDER_POWER : 0;
        updateMotors();
        intakeOn = on;
    }

    private void setGains() {
        shooterMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, 0, D, F));
    }

    private void updateMotors() {
        feederMotor.setPower(feederPower);
        shooterMotor.setPower(0); // The SDK mostly skips this, as the last power was also 0
    }

    private void showTelemetry(double velocity) {
        telemetry.addData("Target Velocity", targetVelocity);
        telemetry.addData("Current Velocity", "%.2f", velocity);
        telemetry.addData("Error", "%.2f", targetVelocity - velocity);
        telemetry.addLine("-------------------------");
        telemetry.addData("Tuning P", "%.4f (D-Pad U/D)", P);
        telemetry.addData("Tuning D", "%.4f (JoyStick Btn L/R)", D);
        telemetry.addData("Tuning F", "%.4f (D-Pad L/R)", F);
        telemetry.addData("Step Size", "%.4f (B Button)", STEP_SIZES[stepIndex]);
    }
}
