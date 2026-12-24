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

    /** Power the hub's P and F terms ask for, limited to the available range. */
    public double power(double reference, double velocity) {
        double u = (f * reference + p * (reference - velocity)) / FULL_OUTPUT;
        return Math.max(-1, Math.min(1, u));
    }

    /** Reference that makes the hub apply this power at this velocity. */
    public double referenceFor(double power, double velocity) {
        return (power * FULL_OUTPUT + p * velocity) / (p + f);
    }

    /** Finds shots as velocity drops of at least minDrop after the feeder starts. */
    public List<Shot> findShots(double minDrop) {
        List<Shot> shots = new ArrayList<>();
        boolean dropping = false;
        double peak = -1, contactTime = 0;
        double low = 0, lowTime = 0;

        for (double[] s : samples) {
            double t = s[0], v = s[2];
            if (t < feedStart) continue;

            if (!dropping) {
                peak = Math.max(peak, v);
                if (v >= peak - 0.35 * minDrop) {
                    contactTime = t;
                }
                if (v <= peak - minDrop) {
                    dropping = true;
                    low = v;
                    lowTime = t;
                }
            } else if (v < low) {
                low = v;
                lowTime = t;
            } else if (v >= low + 0.5 * minDrop) {
                shots.add(newShot(contactTime, lowTime));
                dropping = false;
                peak = v;
                contactTime = t;
            }
        }
        if (dropping) shots.add(newShot(contactTime, lowTime));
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
