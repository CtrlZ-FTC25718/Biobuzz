package org.firstinspires.ftc.teamcode.shaping;

import java.util.List;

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
 * one speed while balls touch the wheel. It sees the whole run at once, so it adds speed before a
 * ball arrives. If the motor is too weak to give every ball the goal speed, chasing it would make
 * the first shots fast and the last ones slow, so the shaper can instead choose the highest speed
 * that all shots can share. The power curve is then converted to the velocity reference that makes the hub's
 * PF controller produce it, which leaves feedback active during the shaped run.
 */
public class ReferenceShaper {
    private static final double DT = 0.01;
    private static final int ITERATIONS = 1000;
    /** How much velocity error matters between shots, compared with 1 during a shot. */
    private static final double IDLE_WEIGHT = 0.02;
    /** Penalty on fast power changes. Higher is smoother but reacts less. */
    private static final double SMOOTHNESS = 0.02;
    /** Standard deviation (s) of the filter that removes encoder noise. It adds no lag. */
    private static final double FILTER = 0.01;

    /**
     * Returns the planned run: its reference is what to command, its velocity the prediction, and
     * its target the speed it holds.
     * @param run Latest recording: the baseline, or a shaped run to refine
     * @param goal Wanted velocity (ticks/s)
     * @param minSpeed Lowest speed it may choose to hold (ticks/s). Pass goal to never go lower
     * @param shots When the balls touch the wheel, found in the baseline
     * @param maxSpread Largest acceptable speed difference between shots. The held speed is lowered
     *                  from the goal towards minSpeed until the prediction meets it.
     */
    public static ShooterRun shape(ShooterModel model, ShooterRun run, double goal,
                                   double minSpeed, List<ShooterRun.Shot> shots,
                                   double maxSpread) {
        if (shots.isEmpty()) throw new IllegalArgumentException("No shots found in the baseline");

        int n = (int) (run.duration() / DT) + 1;
        double[] recorded = new double[n]; // Velocity with the measurement delay removed
        double[] oldPower = new double[n];
        double[] weight = new double[n];
        for (int i = 0; i < n; i++) {
            double t = i * DT;
            recorded[i] = filtered(run, t + model.delay);
            oldPower[i] = run.power(run.referenceAt(t), run.velocityAt(t));
            weight[i] = IDLE_WEIGHT;
            for (ShooterRun.Shot shot : shots) {
                double measured = t + model.delay;
                if (measured >= shot.startTime && measured <= shot.endTime) weight[i] = 1;
            }
        }

        double speed = goal;
        double[] power = optimize(model, run.target, speed, recorded, oldPower, weight);
        if (minSpeed < goal && spread(model, run, speed, shots, recorded, oldPower, power) > maxSpread) {
            double low = minSpeed, high = goal;
            for (int i = 0; i < 7; i++) {
                double middle = (low + high) / 2;
                double[] candidate = optimize(model, run.target, middle, recorded, oldPower, weight);
                if (spread(model, run, middle, shots, recorded, oldPower, candidate) > maxSpread) {
                    high = middle;
                } else {
                    low = middle;
                }
            }
            speed = low;
            power = optimize(model, run.target, speed, recorded, oldPower, weight);
        }
        double[] velocity = predict(model, speed - run.target, recorded, oldPower, power);

        ShooterRun plan = run.copySettings(speed);
        int lag = (int) Math.round(model.delay / DT);
        for (int i = 0; i < n; i++) {
            // The hub acts on the delayed velocity, so convert using that one
            double measured = velocity[Math.max(0, i - lag)];
            plan.add(i * DT, run.referenceFor(power[i], measured), measured);
        }
        return plan;
    }

    /** Predicted difference between the fastest and slowest shot. */
    private static double spread(ShooterModel model, ShooterRun run, double speed,
                                 List<ShooterRun.Shot> shots, double[] recorded,
                                 double[] oldPower, double[] power) {
        double[] velocity = predict(model, speed - run.target, recorded, oldPower, power);
        double min = Double.MAX_VALUE, max = -Double.MAX_VALUE;
        for (ShooterRun.Shot shot : shots) {
            int first = Math.max(0, (int) Math.round((shot.startTime - model.delay) / DT));
            int last = Math.min(velocity.length - 1,
                    (int) Math.round((shot.endTime - model.delay) / DT));
            double sum = 0;
            for (int i = first; i <= last; i++) sum += velocity[i];
            double mean = sum / (last - first + 1);
            min = Math.min(min, mean);
            max = Math.max(max, mean);
        }
        return max - min;
    }

    /** Accelerated projected gradient descent on the weighted velocity error. */
    private static double[] optimize(ShooterModel model, double oldTarget, double target,
                                     double[] recorded, double[] oldPower, double[] weight) {
        int n = recorded.length;
        double decay = Math.exp(-DT / model.tau);
        double input = model.gain * (1 - decay);
        double step = 1 / (2 * Math.pow(model.gain / target, 2) + 8 * SMOOTHNESS);

        double[] power = new double[n];
        for (int i = 0; i < n; i++) power[i] = clip(oldPower[i]);
        double[] ahead = power.clone();
        double[] gradient = new double[n];
        double momentum = 1;

        for (int k = 0; k < ITERATIONS; k++) {
            double[] velocity = predict(model, target - oldTarget, recorded, oldPower, ahead);

            // Backward pass: how each power sample affects all later velocity errors
            double later = 0;
            for (int i = n - 1; i >= 0; i--) {
                gradient[i] = input * later;
                later = decay * later
                        + 2 * weight[i] * (velocity[i] - target) / (target * target);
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

    /** The wheel is spun up to the held speed, so startChange is how far that moved. */
    private static double[] predict(ShooterModel model, double startChange, double[] recorded,
                                    double[] oldPower, double[] power) {
        double decay = Math.exp(-DT / model.tau);
        double input = model.gain * (1 - decay);
        double[] velocity = new double[recorded.length];
        double change = startChange;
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
