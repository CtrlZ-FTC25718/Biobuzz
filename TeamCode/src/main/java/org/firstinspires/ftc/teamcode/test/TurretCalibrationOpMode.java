package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

import java.util.ArrayList;
import java.util.List;

/**
 * Fits angle = slope * voltage + offset for both analog sensors of the turret, which were used before the encoder. Turn the
 * turret to each of the ANGLES by hand and press A. B takes back the last one. The motors stay off.
 */
@TeleOp(name = "Turret Calibration")
public class TurretCalibrationOpMode extends OpMode {
    private static final double[] ANGLES = {0, 90, 180, 270}; // Degrees
    private static final int LEFT = 1, RIGHT = 2; // Columns of samples

    private AnalogInput leftInput;
    private AnalogInput rightInput;
    private double leftMaxVoltage; // The voltage jumps back to 0 after this
    private double rightMaxVoltage;

    private final List<double[]> samples = new ArrayList<>(); // Angle in radians, left voltage, right voltage
    private boolean complete = false;
    private String error = null;
    private double[] leftFit, rightFit; // Slope and offset

    @Override
    public void init() {
        leftInput = hardwareMap.get(AnalogInput.class, "leftTurretVoltage");
        rightInput = hardwareMap.get(AnalogInput.class, "rightTurretVoltage");
        CRServo leftServo = hardwareMap.get(CRServo.class, "turretServoLeft");
        CRServo rightServo = hardwareMap.get(CRServo.class, "turretServoRight");
        leftServo.setPower(0);
        rightServo.setPower(0);
        leftMaxVoltage = leftInput.getMaxVoltage();
        rightMaxVoltage = rightInput.getMaxVoltage();

        telemetry.addLine("TURRET SENSOR CALIBRATION");
        telemetry.addLine("Manually position turret.");
        telemetry.addLine("Press A to capture.");
        telemetry.update();
    }

    @Override
    public void loop() {
        double left = leftInput.getVoltage();
        double right = rightInput.getVoltage();
        telemetry.addData("Left Voltage", "%.4f V", left);
        telemetry.addData("Right Voltage", "%.4f V", right);
        telemetry.addData("Left Max Voltage", "%.3f V", leftMaxVoltage);
        telemetry.addData("Right Max Voltage", "%.3f V", rightMaxVoltage);

        boolean valid = Double.isFinite(left) && Double.isFinite(right);
        if (!valid) telemetry.addLine("INVALID SENSOR READING");
        else if (complete) showResults();
        else takeSamples(left, right);
        telemetry.update();
    }

    private void takeSamples(double left, double right) {
        double angle = ANGLES[samples.size()];
        telemetry.addData("Checkpoint", "%.0f Degrees", angle);
        telemetry.addLine("Manually Align Turret");
        telemetry.addLine("Press A to Capture");
        telemetry.addLine("Press B to Retake Previous");

        if (gamepad1.aWasPressed()) {
            samples.add(new double[]{Math.toRadians(angle), left, right});
            if (samples.size() == ANGLES.length) {
                complete = true;
                calculate();
            }
        }
        if (gamepad1.bWasPressed() && !samples.isEmpty()) samples.remove(samples.size() - 1);
        telemetry.addData("Samples Collected", samples.size());
    }

    private void calculate() {
        try {
            if (leftMaxVoltage <= 0 || rightMaxVoltage <= 0) throw new IllegalStateException("Invalid Analog Input Range");
            leftFit = fit(LEFT, leftMaxVoltage);
            rightFit = fit(RIGHT, rightMaxVoltage);
        } catch (IllegalStateException e) {
            error = e.getMessage();
        }
    }

    /** Least squares fit. @return Slope and offset */
    private double[] fit(int sensor, double maxVoltage) {
        double[] voltages = unwrap(sensor, maxVoltage);
        double meanVoltage = 0, meanAngle = 0;
        for (int i = 0; i < voltages.length; i++) {
            meanVoltage += voltages[i];
            meanAngle += samples.get(i)[0];
        }
        meanVoltage /= voltages.length;
        meanAngle /= voltages.length;

        double numerator = 0, denominator = 0;
        for (int i = 0; i < voltages.length; i++) {
            double dv = voltages[i] - meanVoltage;
            numerator += dv * (samples.get(i)[0] - meanAngle);
            denominator += dv * dv;
        }
        if (denominator < 1e-10) throw new IllegalStateException("Sensor has no voltage variation");
        double slope = numerator / denominator;
        return new double[]{slope, meanAngle - slope * meanVoltage};
    }

    /** The voltages of a sensor without the jumps between 0 and the highest voltage. */
    private double[] unwrap(int sensor, double maxVoltage) {
        double[] voltages = new double[samples.size()];
        voltages[0] = samples.get(0)[sensor];
        for (int i = 1; i < voltages.length; i++) {
            double change = samples.get(i)[sensor] - samples.get(i - 1)[sensor];
            if (change > maxVoltage / 2) change -= maxVoltage;
            else if (change < -maxVoltage / 2) change += maxVoltage;
            voltages[i] = voltages[i - 1] + change;
        }
        return voltages;
    }

    private void showResults() {
        if (error == null) {
            telemetry.addLine("CALIBRATION COMPLETE");
            telemetry.addLine("--------------------");
            telemetry.addData("Left Slope (mL)", "%.6f", leftFit[0]);
            telemetry.addData("Left Offset (bL)", "%.6f", leftFit[1]);
            telemetry.addLine("--------------------");
            telemetry.addData("Right Slope (mR)", "%.6f", rightFit[0]);
            telemetry.addData("Right Offset (bR)", "%.6f", rightFit[1]);
            telemetry.addLine("--------------------");
            telemetry.addLine("Left: theta = mL * V + bL");
            telemetry.addLine("Right: theta = mR * V + bR");
        } else {
            telemetry.addLine("CALIBRATION FAILED");
            telemetry.addData("Error", error);
        }
        telemetry.addData("Samples", samples.size());
    }
}
