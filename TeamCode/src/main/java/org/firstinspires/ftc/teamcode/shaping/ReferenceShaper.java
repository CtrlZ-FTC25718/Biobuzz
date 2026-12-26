package org.firstinspires.ftc.teamcode.shaping;

/**
 * Turns a recorded run into a shaped reference for the next one.
 *
 * The balls slow the wheel by about the same amount at the same times on every run. The recording
 * therefore already contains their effect, and the model only has to predict what a CHANGE in power
 * adds to it:
 *
 *     new velocity = recorded velocity + model(new power - recorded power)
 *
 * The shaper searches for the power curve, limited to 0-100%, that keeps the velocity closest to
 * the target from the feeder starting to the end of the run. It does not need to know when each
 * ball arrives. It sees the whole run at once, so it adds speed before the velocity would drop.
 * The largest errors, and errors on the slow side, can be made to count more than the rest.
 *
 * The power curve is then converted to the velocity reference that makes the hub's PF controller
 * produce it, which leaves feedback active during the shaped run.
 * Where the plan needs full power, the reference is raised further so that a small prediction error
 * does not take power away.
 */
public class ReferenceShaper {
    private static final double DT = 0.01;
    private static final int ITERATIONS = 1000;
    /** How much velocity error matters before the feeder starts, compared with 1 after. */
    private static final double IDLE_WEIGHT = 0.02;
    /** Penalty on fast power changes. Higher is smoother but reacts less. */
    private static final double SMOOTHNESS = 0.1;
    /** Standard deviation (s) of the filter that removes encoder noise. It adds no lag. */
    private static final double FILTER = 0.03;
    /** Extra power asked for where the plan needs full power, as a fraction of full power. */
    private static final double FULL_POWER_MARGIN = 0.3;
    /** Standard deviation (s) used to fade the margin in and out. */
    private static final double MARGIN_FADE = 0.03;

    /**
     * Returns the planned run: its reference is what to command, its velocity the prediction.
     * @param run The baseline, or the baseline blended with later attempts
     * @param peakWeight 0 counts all errors by their size, 1 almost ignores all but the largest
     * @param slowWeight How many times more a velocity below the target counts than one above it
     */
    public static ShooterRun shape(ShooterModel model, ShooterRun run, double peakWeight,
                                   double slowWeight) {
        peakWeight = clip(peakWeight);
        slowWeight = Math.max(1, slowWeight);

        int n = (int) (run.duration() / DT) + 1;
        double[] recorded = new double[n]; // Velocity with the measurement delay removed
        double[] oldPower = new double[n];
        double[] weight = new double[n];
        for (int i = 0; i < n; i++) {
            double t = i * DT;
            recorded[i] = filtered(run, t + model.delay);
            oldPower[i] = run.power(run.referenceAt(t), run.velocityAt(t));
            weight[i] = t + model.delay >= run.feedStart ? 1 : IDLE_WEIGHT;
        }

        // Plan without the peak weight first, to learn how large the largest error is
        double[] power = optimize(model, run.target, recorded, oldPower, weight, 0, 1, slowWeight);
        double[] velocity = predict(model, recorded, oldPower, power);
        if (peakWeight > 0) {
            double largest = 1;
            for (int i = 0; i < n; i++) {
                if (weight[i] == 1) largest = Math.max(largest, Math.abs(velocity[i] - run.target));
            }
            power = optimize(model, run.target, recorded, oldPower, weight,
                    peakWeight, largest, slowWeight);
            velocity = predict(model, recorded, oldPower, power);
        }

        ShooterRun plan = run.copySettings();
        int lag = (int) Math.round(model.delay / DT);
        for (int i = 0; i < n; i++) {
            // The hub acts on the delayed velocity, so convert using that one
            double measured = velocity[Math.max(0, i - lag)];
            double request = power[i] + FULL_POWER_MARGIN * nearFullPower(power, i);
            plan.add(i * DT, run.referenceFor(request, measured), measured);
        }
        return plan;
    }

    /** Returns 1 where the power stays at full, 0 where it does not, and fades in between. */
    private static double nearFullPower(double[] power, int center) {
        int reach = (int) Math.round(4 * MARGIN_FADE / DT);
        double full = 0, total = 0;
        for (int offset = -reach; offset <= reach; offset++) {
            double w = Math.exp(-0.5 * Math.pow(offset * DT / MARGIN_FADE, 2));
            total += w;
            int i = center + offset;
            if (i >= 0 && i < power.length && power[i] > 0.97) full += w;
        }
        return full / total;
    }

    /** Accelerated projected gradient descent on the weighted velocity error. */
    private static double[] optimize(ShooterModel model, double target, double[] recorded,
                                     double[] oldPower, double[] weight,
                                     double peakWeight, double largest, double slowWeight) {
        int n = recorded.length;
        double decay = Math.exp(-DT / model.tau);
        double input = model.gain * (1 - decay);
        double steepest = slowWeight * (1 + 4 * peakWeight); // Keeps the steps small enough to converge
        double step = 1 / (2 * steepest * Math.pow(model.gain / target, 2) + 8 * SMOOTHNESS);

        double[] power = new double[n];
        for (int i = 0; i < n; i++) power[i] = clip(oldPower[i]);
        double[] ahead = power.clone();
        double[] gradient = new double[n];
        double momentum = 1;

        for (int k = 0; k < ITERATIONS; k++) {
            double[] velocity = predict(model, recorded, oldPower, ahead);

            // Backward pass: how each power sample affects all later velocity errors
            double later = 0;
            for (int i = n - 1; i >= 0; i--) {
                gradient[i] = input * later;
                double error = velocity[i] - target;
                double relative = Math.min(1, Math.abs(error) / largest);
                double importance = weight[i] * (error < 0 ? slowWeight : 1)
                        * (1 - peakWeight + peakWeight * Math.pow(relative, 4));
                later = decay * later + 2 * importance * error / (target * target);
            }
            for (int i = 1; i < n; i++) {
                double change = 2 * SMOOTHNESS * (ahead[i] - ahead[i - 1]);
                gradient[i] += change;
                gradient[i - 1] -= change;
            }

            double nextMomentum = (1 + Math.sqrt(1 + 4 * momentum * momentum)) / 2;
            for (int i = 0; i < n; i++) {
                double next = clip(ahead[i] - step * gradient[i]);
                ahead[i] = next + (momentum - 1) / nextMomentum * (next - power[i]);
                power[i] = next;
            }
            momentum = nextMomentum;
        }
        return power;
    }

    private static double[] predict(ShooterModel model, double[] recorded,
                                    double[] oldPower, double[] power) {
        double decay = Math.exp(-DT / model.tau);
        double input = model.gain * (1 - decay);
        double[] velocity = new double[recorded.length];
        double change = 0;
        for (int i = 0; i < recorded.length; i++) {
            velocity[i] = recorded[i] + change;
            change = decay * change + input * (power[i] - oldPower[i]);
        }
        return velocity;
    }

    private static double filtered(ShooterRun run, double t) {
        double sum = 0, total = 0;
        for (double offset = -3 * FILTER; offset <= 3 * FILTER; offset += FILTER / 4) {
            double w = Math.exp(-0.5 * Math.pow(offset / FILTER, 2));
            sum += w * run.velocityAt(t + offset);
            total += w;
        }
        return sum / total;
    }

    private static double clip(double power) {
        return Math.max(0, Math.min(1, power));
    }
}
