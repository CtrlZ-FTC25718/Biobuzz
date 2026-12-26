package org.firstinspires.ftc.teamcode.shaping;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Reference and velocity over time for one four ball run, either recorded or planned.
 * Time 0 is the start of recording; the feeder starts at feedStart.
 */
public class ShooterRun {
    /** Hub PIDF output that corresponds to full motor power. */
    private static final double FULL_OUTPUT = 32767.0;

    /** Time step (s) used for averaging. */
    private static final double STEP = 0.01;
    /** Length of time (s) averaged to smooth out encoder noise. */
    private static final double WINDOW = 0.1;

    public final double target, p, f, feederPower, feedStart;
    private final List<double[]> samples = new ArrayList<>(); // {time, reference, velocity}

    public ShooterRun(double target, double p, double f, double feederPower, double feedStart) {
        this.target = target;
        this.p = p;
        this.f = f;
        this.feederPower = feederPower;
        this.feedStart = feedStart;
    }

    /**
     * Averages repeated runs. Encoder noise differs between runs and cancels out, while the effect
     * of the balls repeats and stays. All runs must have the same settings.
     */
    public static ShooterRun average(List<ShooterRun> runs) {
        ShooterRun first = runs.get(0);
        double duration = first.duration();
        for (ShooterRun run : runs) duration = Math.min(duration, run.duration());

        ShooterRun average = first.copySettings();
        for (int i = 0; i * STEP <= duration; i++) {
            double velocity = 0;
            for (ShooterRun run : runs) velocity += run.velocityAt(i * STEP) / runs.size();
            average.add(i * STEP, first.referenceAt(i * STEP), velocity);
        }
        return average;
    }

    /**
     * Blends a newer run into this one. Velocity and power are blended separately, which keeps the
     * link between them that the shaper relies on even though the runs had different references.
     * @param weight Share of the newer run, 0 to 1
     */
    public ShooterRun blend(ShooterRun newer, double weight) {
        ShooterRun result = copySettings();
        double duration = Math.min(duration(), newer.duration());
        for (int i = 0; i * STEP <= duration; i++) {
            double t = i * STEP;
            double velocity = mix(velocityAt(t), newer.velocityAt(t), weight);
            double power = mix(power(referenceAt(t), velocityAt(t)),
                    newer.power(newer.referenceAt(t), newer.velocityAt(t)), weight);
            result.add(t, referenceFor(power, velocity), velocity);
        }
        return result;
    }

    private static double mix(double older, double newer, double weight) {
        return older + weight * (newer - older);
    }

    /** Typical (RMS) distance between the smoothed velocity and the target while firing. */
    public double firingError() {
        double sum = 0;
        int count = 0;
        for (double t = feedStart; t <= duration(); t += STEP) {
            sum += Math.pow(averageVelocityAt(t) - target, 2);
            count++;
        }
        return count == 0 ? 0 : Math.sqrt(sum / count);
    }

    public boolean sameSettings(ShooterRun other) {
        return target == other.target && p == other.p && f == other.f
                && feederPower == other.feederPower && feedStart == other.feedStart;
    }

    /** An empty run with the same settings as this one. */
    public ShooterRun copySettings() {
        return new ShooterRun(target, p, f, feederPower, feedStart);
    }

    public void add(double time, double reference, double velocity) {
        samples.add(new double[]{time, reference, velocity});
    }

    public int size() {
        return samples.size();
    }

    public double duration() {
        return samples.isEmpty() ? 0 : samples.get(samples.size() - 1)[0];
    }

    public double referenceAt(double t) {
        return interpolate(t, 1);
    }

    public double velocityAt(double t) {
        return interpolate(t, 2);
    }

    /** Mean velocity around time t, without most of the encoder noise. */
    public double averageVelocityAt(double t) {
        double sum = 0;
        int half = (int) Math.round(WINDOW / STEP / 2);
        for (int i = -half; i <= half; i++) sum += velocityAt(t + i * STEP);
        return sum / (2 * half + 1);
    }

    /** Power the hub's P and F terms ask for, limited to the available range. */
    public double power(double reference, double velocity) {
        double u = (f * reference + p * (reference - velocity)) / FULL_OUTPUT;
        return Math.max(-1, Math.min(1, u));
    }

    /** Reference that makes the hub apply this power at this velocity. */
    public double referenceFor(double power, double velocity) {
        return (power * FULL_OUTPUT + p * velocity) / (p + f);
    }

    /** Returns {mean, lowest, highest} smoothed velocity from the feeder starting to the end. */
    public double[] firingVelocity() {
        double sum = 0, low = Double.MAX_VALUE, high = -Double.MAX_VALUE;
        int count = 0;
        for (double t = feedStart; t <= duration(); t += STEP) {
            double v = averageVelocityAt(t);
            sum += v;
            low = Math.min(low, v);
            high = Math.max(high, v);
            count++;
        }
        return new double[]{count == 0 ? 0 : sum / count, low, high};
    }

    private double interpolate(double t, int column) {
        if (samples.isEmpty()) return target;
        int low = 0, high = samples.size() - 1;
        if (t <= samples.get(low)[0]) return samples.get(low)[column];
        if (t >= samples.get(high)[0]) return samples.get(high)[column];
        while (high - low > 1) {
            int mid = (low + high) / 2;
            if (samples.get(mid)[0] <= t) low = mid;
            else high = mid;
        }
        double[] a = samples.get(low), b = samples.get(high);
        return a[column] + (b[column] - a[column]) * (t - a[0]) / (b[0] - a[0]);
    }

    /** Saves as CSV: a settings row, then time, reference, velocity and estimated power. */
    public void save(File file) throws IOException {
        try (BufferedWriter out = new BufferedWriter(new FileWriter(file))) {
            out.write("Target,P,F,FeederPower,FeedStart\n");
            out.write(target + "," + p + "," + f + "," + feederPower + "," + feedStart + "\n");
            out.write("Time,Reference,Velocity,EstimatedPower\n");
            for (double[] s : samples) {
                out.write(String.format(Locale.US, "%.4f,%.2f,%.2f,%.4f\n",
                        s[0], s[1], s[2], power(s[1], s[2])));
            }
        }
    }

    public static ShooterRun load(File file) throws IOException {
        try (BufferedReader in = new BufferedReader(new FileReader(file))) {
            in.readLine();
            String[] c = in.readLine().split(",");
            ShooterRun run = new ShooterRun(Double.parseDouble(c[0]), Double.parseDouble(c[1]),
                    Double.parseDouble(c[2]), Double.parseDouble(c[3]), Double.parseDouble(c[4]));
            in.readLine();
            String line;
            while ((line = in.readLine()) != null) {
                c = line.split(",");
                run.add(Double.parseDouble(c[0]), Double.parseDouble(c[1]), Double.parseDouble(c[2]));
            }
            if (run.size() < 2) throw new IOException("No samples in " + file.getName());
            return run;
        } catch (NullPointerException | NumberFormatException | ArrayIndexOutOfBoundsException e) {
            throw new IOException("Damaged file " + file.getName());
        }
    }
}
