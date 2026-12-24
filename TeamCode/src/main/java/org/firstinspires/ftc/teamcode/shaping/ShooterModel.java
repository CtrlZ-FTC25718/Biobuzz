package org.firstinspires.ftc.teamcode.shaping;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.util.List;
import java.util.Properties;

/**
 * First order flywheel model with power (0-1) as input and velocity (ticks/s) as output:
 *
 *     V(s) / U(s) = gain * e^(-delay * s) / (tau * s + 1)
 *
 * This is the "tau * s + b" characteristic equation scaled so that b = 1.
 */
public class ShooterModel {
    public final double gain;   // Steady velocity at full power
    public final double tau;    // Time constant (s)
    public final double delay;  // Command and velocity measurement delay (s)
    public final double rSquared;

    public ShooterModel(double gain, double tau, double delay, double rSquared) {
        this.gain = gain;
        this.tau = tau;
        this.delay = delay;
        this.rSquared = rSquared;
    }

    /** Velocity at time t after stepping from rest to the given power. */
    public double stepResponse(double power, double t) {
        return gain * power * unitStep(t, tau, delay);
    }

    /** Least squares fit to a step from rest. Each sample is {time, velocity}. */
    public static ShooterModel fit(List<double[]> samples, double power) {
        if (samples.size() < 20) throw new IllegalArgumentException("Too few samples");

        double bestError = Double.MAX_VALUE, bestTau = 0, bestDelay = 0;
        for (double delay = 0; delay <= 0.1501; delay += 0.005) {
            // Golden section search for the best time constant at this delay
            double low = 0.02, high = 10;
            double ratio = (Math.sqrt(5) - 1) / 2;
            for (int i = 0; i < 40; i++) {
                double a = high - ratio * (high - low);
                double b = low + ratio * (high - low);
                if (fitError(samples, a, delay)[0] < fitError(samples, b, delay)[0]) high = b;
                else low = a;
            }
            double tau = (low + high) / 2;
            double error = fitError(samples, tau, delay)[0];
            if (error < bestError) {
                bestError = error;
                bestTau = tau;
                bestDelay = delay;
            }
        }

        double mean = 0, total = 0;
        for (double[] s : samples) mean += s[1] / samples.size();
        for (double[] s : samples) total += (s[1] - mean) * (s[1] - mean);

        double finalVelocity = fitError(samples, bestTau, bestDelay)[1];
        if (total <= 0 || finalVelocity < 100) {
            throw new IllegalArgumentException("Wheel did not spin forward. Check motor and encoder");
        }
        return new ShooterModel(finalVelocity / power, bestTau, bestDelay, 1 - bestError / total);
    }

    /** Returns {sum of squared errors, best final velocity}. */
    private static double[] fitError(List<double[]> samples, double tau, double delay) {
        double yx = 0, xx = 0, yy = 0;
        for (double[] s : samples) {
            double x = unitStep(s[0], tau, delay);
            yx += s[1] * x;
            xx += x * x;
            yy += s[1] * s[1];
        }
        if (xx == 0) return new double[]{yy, 0};
        return new double[]{yy - yx * yx / xx, yx / xx};
    }

    private static double unitStep(double t, double tau, double delay) {
        return t <= delay ? 0 : 1 - Math.exp(-(t - delay) / tau);
    }

    public void save(File file) throws IOException {
        Properties p = new Properties();
        p.setProperty("gain", Double.toString(gain));
        p.setProperty("tau", Double.toString(tau));
        p.setProperty("delay", Double.toString(delay));
        p.setProperty("rSquared", Double.toString(rSquared));
        try (FileOutputStream out = new FileOutputStream(file)) {
            p.store(out, "Shooter first order model");
        }
    }

    public static ShooterModel load(File file) throws IOException {
        Properties p = new Properties();
        try (FileInputStream in = new FileInputStream(file)) {
            p.load(in);
        }
        try {
            return new ShooterModel(
                    Double.parseDouble(p.getProperty("gain")),
                    Double.parseDouble(p.getProperty("tau")),
                    Double.parseDouble(p.getProperty("delay")),
                    Double.parseDouble(p.getProperty("rSquared")));
        } catch (NullPointerException | NumberFormatException e) {
            throw new IOException("Damaged file " + file.getName());
        }
    }
}
