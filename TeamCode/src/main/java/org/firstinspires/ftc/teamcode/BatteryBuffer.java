package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Scales motor power so a full battery drives the robot like the battery it was tuned with.
 * In OpModes that use Robot, the voltage comes from BatteryModel, which knows the drop from the present motor powers before
 * it can be measured. In others, or if the model fails, it is the measured voltage, smoothed, which lags behind.
 */
@Config
public class BatteryBuffer {
    /** When false, motors get their powers and gains uncorrected. BatteryModel still predicts for BatteryLog, which changes nothing. */
    public static boolean ENABLED = true;
    /** Battery voltage under load while the drive and the shot plans were tuned. */
    public static double NOMINAL_VOLTAGE = 12.5;
    private static final double SMOOTHING_SECONDS = 0.5;
    private static final double READ_SECONDS = 0.1; // Each read takes time on the hub
    private static final double MIN_SCALE = 0.8;
    private static final double MIN_PREDICTION = 7, MAX_PREDICTION = 14.5; // Volts. Others are not used
    private static final double PREDICTION_SECONDS = 0.3; // An older prediction is not used, such as from the last OpMode

    // Shared by all buffers, as there is only one battery
    private static double prediction = Double.NaN;
    private static final ElapsedTime predictionTimer = new ElapsedTime();

    private final VoltageSensor sensor;
    private final ElapsedTime timer = new ElapsedTime();
    private double voltage;

    public BatteryBuffer(HardwareMap hardwareMap) {
        this.sensor = hardwareMap.get(VoltageSensor.class, "PenguinHub2");
        this.voltage = this.sensor.getVoltage();
    }

    /** Sets the voltage from BatteryModel for all buffers. Robot does this in every loop. */
    static void setPrediction(double voltage) {
        if (!(voltage > MIN_PREDICTION && voltage < MAX_PREDICTION)) return;
        prediction = voltage;
        predictionTimer.reset();
    }

    /** Battery voltage with the present load. */
    public double getVoltage() {
        if (prediction > 0 && predictionTimer.seconds() < PREDICTION_SECONDS) {
            this.voltage = prediction; // The smoothing goes on from here if the predictions stop
            this.timer.reset();
            return prediction;
        }
        double dt = this.timer.seconds();
        if (dt >= READ_SECONDS) {
            this.timer.reset();
            double reading = this.sensor.getVoltage();
            this.voltage += (reading - this.voltage) * Math.min(1, dt / SMOOTHING_SECONDS);
        }
        return this.voltage;
    }

    /** What to multiply a power by. Above 1 on a low battery, but never more than maxScale. */
    public double getScale(double maxScale) {
        if (!ENABLED) return 1;
        double v = this.getVoltage();
        if (!(v > 1)) return 1; // Bad reading
        return Range.clip(NOMINAL_VOLTAGE / v, MIN_SCALE, maxScale);
    }
}
