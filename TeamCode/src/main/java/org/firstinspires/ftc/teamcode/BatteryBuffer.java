package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Scales motor power so a full battery drives the robot like the battery it was tuned with.
 * The voltage is smoothed, so the scale does not react to the short dips the motors cause themselves.
 */
@Config
public class BatteryBuffer {
    /** Battery voltage under load while the drive and the shot plans were tuned. */
    public static double NOMINAL_VOLTAGE = 12.5;
    private static final double SMOOTHING_SECONDS = 0.5;
    private static final double READ_SECONDS = 0.1; // Each read takes time on the hub
    private static final double MIN_SCALE = 0.8;

    private final VoltageSensor sensor;
    private final ElapsedTime timer = new ElapsedTime();
    private double voltage;

    public BatteryBuffer(HardwareMap hardwareMap) {
        this.sensor = hardwareMap.get(VoltageSensor.class, "PenguinHub2");
        this.voltage = this.sensor.getVoltage();
    }

    /** Smoothed battery voltage. */
    public double getVoltage() {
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
        double v = this.getVoltage();
        if (!(v > 1)) return 1; // Bad reading
        return Range.clip(NOMINAL_VOLTAGE / v, MIN_SCALE, maxScale);
    }
}
