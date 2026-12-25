package org.firstinspires.ftc.teamcode.shaping;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Reference and velocity over time for one four ball run, either recorded or planned.
 * Time 0 is the start of recording; the feeder starts at feedStart.
 */
public class ShooterRun {
    /** Hub PIDF output that corresponds to full motor power. */
    private static final double FULL_OUTPUT = 32767.0;

    /** Balls fired in every run. */
    public static final int BALLS = 4;
    /** Time step (s) used to search for shots. */
    private static final double STEP = 0.01;
    /** Time (s) averaged before and after a possible shot. Shots closer than this are merged. */
    private static final double WINDOW = 0.08;

    public final double target, p, f, feederPower, feedStart;
    private final List<double[]> samples = new ArrayList<>(); // {time, reference, velocity}

    public ShooterRun(double target, double p, double f, double feederPower, double feedStart) {
        this.target = target;
        this.p = p;
        this.f = f;
        this.feederPower = feederPower;
        this.feedStart = feedStart;
    }

    /** One ball: when it touched the wheel, when it left, and the mean wheel speed in between. */
    public static class Shot {
        public final double startTime, endTime, velocity;

        Shot(double startTime, double endTime, double velocity) {
            this.startTime = startTime;
            this.endTime = endTime;
            this.velocity = velocity;
        }

        /** Middle of the drop. */
        public double time() {
            return (startTime + endTime) / 2;
        }
    }

    /** An empty run with the same settings as this one but another target. */
    public ShooterRun copySettings(double target) {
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

    /** Mean velocity around time t, over the same length of time the shot search averages. */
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

    /**
     * Finds up to BALLS shots after the feeder starts, in time order.
     *
     * The measured velocity jumps by an encoder step (20 ticks/s) or more between readings, so
     * single readings can't be trusted. This compares the mean velocity just before and just after
     * each moment instead, which cancels the jumps but still shows the step down a ball causes.
     * The largest drops are taken first.
     * @param minDrop Smallest drop in mean velocity that can be a shot
     */
    public List<Shot> findShots(double minDrop) {
        int n = (int) (duration() / STEP) + 1;
        int window = (int) Math.round(WINDOW / STEP);

        double[] drop = new double[n];
        for (int i = window; i < n - window; i++) {
            if (i * STEP < feedStart) continue;
            for (int k = 1; k <= window; k++) {
                drop[i] += (velocityAt((i - k) * STEP) - velocityAt((i + k) * STEP)) / window;
            }
        }

        List<Shot> shots = new ArrayList<>();
        while (shots.size() < BALLS) {
            int largest = 0;
            for (int i = 1; i < n; i++) {
                if (drop[i] > drop[largest]) largest = i;
            }
            if (drop[largest] < minDrop) break;
            double time = largest * STEP;
            shots.add(newShot(time - WINDOW / 2, time + WINDOW / 2));

            // The same ball also shows up in the moments around it
            for (int i = Math.max(0, largest - window); i <= Math.min(n - 1, largest + window); i++) {
                drop[i] = 0;
            }
        }
        Collections.sort(shots, (a, b) -> Double.compare(a.startTime, b.startTime));
        return shots;
    }

    /**
     * Measures this run's speeds at shot times found in another run. Use the baseline's shots for a
     * shaped run: good shaping hides the drops, so they can't be found in the shaped run itself.
     */
    public List<Shot> shotsAt(List<Shot> times) {
        List<Shot> shots = new ArrayList<>();
        for (Shot shot : times) shots.add(newShot(shot.startTime, shot.endTime));
        return shots;
    }

    private Shot newShot(double start, double end) {
        double sum = 0;
        int count = 0;
        for (double[] s : samples) {
            if (s[0] < start || s[0] > end) continue;
            sum += s[2];
            count++;
        }
        return new Shot(start, end, sum / count);
    }

    /** Difference between the fastest and slowest shot. */
    public static double spread(List<Shot> shots) {
        if (shots.isEmpty()) return 0;
        double min = Double.MAX_VALUE, max = -Double.MAX_VALUE;
        for (Shot shot : shots) {
            min = Math.min(min, shot.velocity);
            max = Math.max(max, shot.velocity);
        }
        return max - min;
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
