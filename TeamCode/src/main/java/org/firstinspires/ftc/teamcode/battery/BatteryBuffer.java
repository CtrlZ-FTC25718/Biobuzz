package org.firstinspires.ftc.teamcode.battery;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Scales motor power so that a full battery drives the robot like the one it was tuned with.
 * With Robot, the voltage is the prediction of {@link BatteryModel}, which knows the drop from the motor powers before it can be
 * measured. Without one, it is the measured voltage, smoothed, which lags behind.
 */
@Config
public class BatteryBuffer {
    /** When false, motors get their powers and gains uncorrected. */
    public static boolean ENABLED = true;
    /** Battery voltage under load while the drive and the shots were tuned. */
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
    private final ElapsedTime readTimer = new ElapsedTime();
    private double voltage;

    /** Reads the voltage once, so that it is known before the first loop. */
    public BatteryBuffer(HardwareMap hardwareMap) {
        sensor = hardwareMap.get(VoltageSensor.class, "PenguinHub2");
        voltage = sensor.getVoltage();
    }

    /** Sets the voltage from {@link BatteryModel} for all buffers. Robot does this in every loop. */
    static void setPrediction(double voltage) {
        boolean usable = voltage > MIN_PREDICTION && voltage < MAX_PREDICTION;
        if (!usable) return;
        prediction = voltage;
        predictionTimer.reset();
    }

    /** Battery voltage with the present load. */
    public double getVoltage() {
        boolean predicted = prediction > 0 && predictionTimer.seconds() < PREDICTION_SECONDS;
        if (predicted) {
            readTimer.reset();
            voltage = prediction; // The smoothing goes on from here if the predictions stop
            return voltage;
        }
        double dt = readTimer.seconds();
        if (dt >= READ_SECONDS) {
            readTimer.reset();
            voltage += (sensor.getVoltage() - voltage) * Math.min(1, dt / SMOOTHING_SECONDS);
        }
        return voltage;
    }

    /** What to multiply a power by. Above 1 on a low battery, but never more than maxScale. */
    public double getScale(double maxScale) {
        if (!ENABLED) return 1;
        double volts = getVoltage();
        if (!(volts > 1)) return 1; // Bad reading
        return Range.clip(NOMINAL_VOLTAGE / volts, MIN_SCALE, maxScale);
    }
}
