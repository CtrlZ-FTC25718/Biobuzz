
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

import java.util.ArrayList;

@TeleOp(name = "Turret Calibration")
public class TurretCalibrationOpMode extends OpMode {

    // Hardware Attributes
    private AnalogInput leftInput;
    private AnalogInput rightInput;

    private CRServo leftServo;
    private CRServo rightServo;

    // Class Constants
    private static final double[] ANGLES = {0, 90, 180, 270};

    // Experimental Data
    // Each sample contains:
    // [Angle (Radians), Left Voltage, Right Voltage]
    private final ArrayList<double[]> samples = new ArrayList<>();

    // Instance Attributes
    private int checkpoint = 0;
    private boolean complete = false;
    private boolean successful = false;
    private String error = "";

    // Analog Input Voltage Ranges
    private double leftMaxVoltage;
    private double rightMaxVoltage;

    // Identified Regression Coefficients
    private double mL, bL, mR, bR;

    /**
     * Initializes analog sensors and prepares calibration.
     * No motor commands are issued.
     */
    @Override
    public void init() {

        leftInput = hardwareMap.get(
                AnalogInput.class, "leftTurretVoltage");

        rightInput = hardwareMap.get(
                AnalogInput.class, "rightTurretVoltage");

        leftServo = hardwareMap.get(CRServo.class, "turretServoLeft");
        rightServo = hardwareMap.get(CRServo.class, "turretServoRight");

        leftServo.setPower(0);
        rightServo.setPower(0);

        leftMaxVoltage = leftInput.getMaxVoltage();
        rightMaxVoltage = rightInput.getMaxVoltage();

        telemetry.addLine("TURRET SENSOR CALIBRATION");
        telemetry.addLine("Manually position turret.");
        telemetry.addLine("Press A to capture.");
        telemetry.update();
    }

    /**
     * Main calibration loop.
     * Collects voltage measurements at known angular positions.
     */
    @Override
    public void loop() {


        // Read Analog Sensor Voltages
        double left = leftInput.getVoltage();
        double right = rightInput.getVoltage();

        // Display Live Sensor Measurements
        telemetry.addData("Left Voltage", "%.4f V", left);
        telemetry.addData("Right Voltage", "%.4f V", right);

        telemetry.addData("Left Max Voltage", "%.3f V", leftMaxVoltage);
        telemetry.addData("Right Max Voltage", "%.3f V", rightMaxVoltage);

        // Check for Invalid Analog Measurements
        if (!Double.isFinite(left) || !Double.isFinite(right)) {
            telemetry.addLine("INVALID SENSOR READING");
            telemetry.update();
            return;
        }

        if (complete) {
            displayResults();
            return;
        }

        // Display Current Calibration Checkpoint
        telemetry.addData(
                "Checkpoint",
                "%.0f Degrees",
                ANGLES[checkpoint]);

        telemetry.addLine("Manually Align Turret");
        telemetry.addLine("Press A to Capture");
        telemetry.addLine("Press B to Retake Previous");

        // Record Both Sensor Voltages
        if (gamepad1.aWasPressed()) {

            samples.add(new double[]{
                    Math.toRadians(ANGLES[checkpoint]),
                    left,
                    right
            });

            checkpoint++;

            // Perform Regression After Final Measurement
            if (checkpoint >= ANGLES.length) {
                complete = true;
                calculate();
            }
        }

        // Retake Previous Measurement
        if (gamepad1.bWasPressed() && checkpoint > 0) {

            checkpoint--;
            samples.remove(samples.size() - 1);
        }

        telemetry.addData("Samples Collected", samples.size());
        telemetry.update();
    }

    /**
     * Unwraps analog voltage measurements.
     *
     * Corrects discontinuities when a sensor voltage
     * crosses its electrical wraparound boundary.
     */
    private double unwrapVoltage(
            double current,
            double previous,
            double period) {

        double difference = current - previous;

        if (difference > period / 2.0) {
            difference -= period;
        } else if (difference < -period / 2.0) {
            difference += period;
        }

        return difference;
    }

    /**
     * Performs independent least-squares regression.
     *
     * Model:
     * Angle = m * Voltage + b
     *
     * @param sensor 1 for left, 2 for right
     * @param period Analog voltage wraparound period
     * @return double[2] containing slope and intercept
     */
    private double[] regress(int sensor, double period) {

        int n = samples.size();

        double[] voltage = new double[n];
        double[] angle = new double[n];

        // Extract Measurements and Unwrap Voltage
        for (int i = 0; i < n; i++) {

            double[] sample = samples.get(i);

            angle[i] = sample[0];

            double raw = sample[sensor];

            if (i == 0) {
                voltage[i] = raw;
            } else {

                // Compare Current Voltage Against Previous Raw Voltage
                double previousRaw = samples.get(i - 1)[sensor];

                double difference = unwrapVoltage(
                        raw,
                        previousRaw,
                        period
                );

                // Reconstruct Continuous Voltage
                voltage[i] = voltage[i - 1] + difference;
            }
        }

        // Calculate Regression Means
        double meanV = 0.0;
        double meanA = 0.0;

        for (int i = 0; i < n; i++) {
            meanV += voltage[i];
            meanA += angle[i];
        }

        meanV /= n;
        meanA /= n;

        // Calculate Least-Squares Slope
        double numerator = 0.0;
        double denominator = 0.0;

        for (int i = 0; i < n; i++) {

            double dv = voltage[i] - meanV;
            double da = angle[i] - meanA;

            numerator += dv * da;
            denominator += dv * dv;
        }

        if (denominator < 1e-10) {
            throw new IllegalStateException(
                    "Sensor has no voltage variation"
            );
        }

        double slope = numerator / denominator;
        double intercept = meanA - slope * meanV;

        return new double[]{slope, intercept};
    }


    /**
     * Calculates independent sensor calibration coefficients.
     */
    private void calculate() {

        try {

            if (samples.size() != ANGLES.length) {
                throw new IllegalStateException(
                        "Insufficient Calibration Data");
            }

            if (leftMaxVoltage <= 0 || rightMaxVoltage <= 0) {
                throw new IllegalStateException(
                        "Invalid Analog Input Range");
            }

            // Independent Left Sensor Regression
            double[] left = regress(1, leftMaxVoltage);

            mL = left[0];
            bL = left[1];

            // Independent Right Sensor Regression
            double[] right = regress(2, rightMaxVoltage);

            mR = right[0];
            bR = right[1];

            successful = true;

        } catch (Exception e) {

            error = e.getMessage();
            successful = false;
        }
    }

    /**
     * Displays identified calibration parameters.
     */
    private void displayResults() {

        if (successful) {

            telemetry.addLine("CALIBRATION COMPLETE");

            telemetry.addLine("--------------------");

            telemetry.addData("Left Slope (mL)", "%.6f", mL);
            telemetry.addData("Left Offset (bL)", "%.6f", bL);

            telemetry.addLine("--------------------");

            telemetry.addData("Right Slope (mR)", "%.6f", mR);
            telemetry.addData("Right Offset (bR)", "%.6f", bR);

            telemetry.addLine("--------------------");

            telemetry.addLine("Left: theta = mL * V + bL");
            telemetry.addLine("Right: theta = mR * V + bR");

        } else {

            telemetry.addLine("CALIBRATION FAILED");
            telemetry.addData("Error", error);
        }

        telemetry.addData("Samples", samples.size());
        telemetry.update();
    }

    /**
     * Returns collected calibration measurements.
     */
    public ArrayList<double[]> getSamples() {
        return samples;
    }
}
