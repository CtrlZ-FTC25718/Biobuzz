package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.Range;

/**
 * Greybox model of the battery voltage under the load of the motors:
 *
 *   voltage = base + sum of COEFFICIENTS[i] * load[i]
 *
 * A motor at power u and speed w draws about u * (u * V - k * w) / R from the battery, so each load is a power squared, or
 * a power times a speed, see getLoads(). The base is the voltage without load.
 * The coefficients are fixed here in the code. Nothing is fitted on the robot, and no file is read or written. Only the base
 * follows the measured voltage, as it depends on how charged the battery is and falls during a run.
 */
public class BatteryModel {
    static final int DRIVE = 0, DRIVE_SPEED = 1, WHEEL = 2, WHEEL_SPEED = 3, FEEDER = 4, INTAKE_FRONT = 5, INTAKE_BACK = 6, TURRET = 7;
    /**
     * Volts per unit of load, in the order above. Least squares fit to 78 runs (81413 loops) of December 29, 12:43 to 20:01, with the
     * base following as below. To change them, fit new ones to the BatteryLog files.
     */
    static final double[] COEFFICIENTS = {-0.810940, 0.411299, -0.713903, 0.354341, -0.428063, -0.109007, -0.372433, -0.031196};

    private static final double BASE_SECONDS = 0.2; // How quickly the base follows the measured voltage
    private static final double MAX_ERROR = 0.6; // Volts. A larger error counts as this much, so that one bad reading can't spoil the base
    private static final double MIN_VOLTS = 6, MAX_VOLTS = 15; // Other readings are wrong

    private double base;

    /** The voltage is of the battery at rest. */
    public BatteryModel(double restVoltage) {
        base = isValid(restVoltage) ? restVoltage : 12.5;
    }

    /**
     * Speeds are in inches and radians per second, with forward and left as positive.
     * @param drive Powers of leftFront, rightFront, leftRear, rightRear
     * @param wheel Power that the velocity control gives the flywheel
     * @param wheelSpeed In encoder ticks per second
     */
    static double[] getLoads(double[] drive, double forward, double left, double turn, double wheel, double wheelSpeed,
                             double feeder, double intakeFront, double intakeBack, double turret) {
        double t = 16 * turn; // Half the length and width of the wheel base, about
        double[] speeds = {forward - left - t, forward + left + t, forward + left - t, forward - left + t};
        double[] loads = new double[COEFFICIENTS.length];
        for (int i = 0; i < drive.length; i++) {
            loads[DRIVE] += square(drive[i]);
            loads[DRIVE_SPEED] += drive[i] * speeds[i] / 60;
        }
        loads[WHEEL] = square(wheel);
        loads[WHEEL_SPEED] = wheel * wheelSpeed / 1400;
        loads[FEEDER] = square(feeder);
        loads[INTAKE_FRONT] = square(intakeFront);
        loads[INTAKE_BACK] = square(intakeBack);
        loads[TURRET] = square(turret);
        return loads;
    }

    /** The voltage to expect with these loads, before the battery shows it. */
    public double predict(double[] loads) {
        double voltage = base;
        for (int i = 0; i < loads.length; i++) voltage += COEFFICIENTS[i] * loads[i];
        return voltage;
    }

    /** Moves the base toward a reading. The loads are the ones that were on when it was taken. */
    public void updateBase(double voltage, double[] loads, double seconds) {
        double error = voltage - predict(loads);
        if (!isValid(voltage) || !(seconds >= 0) || Double.isNaN(error) || Double.isInfinite(error)) return; // Such as from a bad pose
        base += Range.clip(error, -MAX_ERROR, MAX_ERROR) * Math.min(1, seconds / BASE_SECONDS);
    }

    public double getBase() {
        return base;
    }

    private static boolean isValid(double voltage) {
        return voltage > MIN_VOLTS && voltage < MAX_VOLTS;
    }

    private static double square(double value) {
        return value * value;
    }
}
