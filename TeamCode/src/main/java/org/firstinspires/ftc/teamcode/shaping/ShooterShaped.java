package org.firstinspires.ftc.teamcode.shaping;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

/**
 * Step 3: fires four balls with a shaped reference, and improves the reference after every attempt.
 *
 * The first reference is planned from the model and the baseline. Each attempt is then blended into
 * what was learned so far, and the next reference is planned from that. Progress is saved, so it
 * continues after a restart.
 *
 * Dashboard Field view: chart of the latest attempt, earlier attempts and the baseline.
 * Dashboard graphs: reference, velocity, power_x1000 live, plus baseline in replay.
 */
@TeleOp(name = "Shooter 3: Shaped", group = "Shooter Shaping")
public class ShooterShaped extends FourBallOpMode {
    private final List<ShooterRun> attempts = new ArrayList<>(); // Since this OpMode started
    private ShooterModel model;
    private ShooterRun baseline;
    private ShooterRun learned;         // Baseline blended with every attempt
    private ShooterRun previousLearned; // Before the latest attempt, or null if it can't be undone
    private ShooterRun plan;            // Reference for the next attempt
    private double peakWeight, slowWeight; // Settings used for the plan

    @Override
    public void init() {
        super.init();
        try {
            model = ShooterModel.load(ShapingRig.MODEL_FILE);
        } catch (IOException e) {
            message = "Run Shooter 1: System ID first (" + e.getMessage() + ")";
        }
        if (model != null) {
            try {
                baseline = ShooterRun.load(ShapingRig.BASELINE_FILE);
            } catch (IOException e) {
                message = "Run Shooter 2: Baseline first (" + e.getMessage() + ")";
            }
        }
        if (baseline != null) {
            try {
                learn(ShooterRun.load(ShapingRig.LEARNED_FILE), "Continuing from earlier attempts");
            } catch (IOException e) {
                learn(baseline, "Reference built from the baseline");
            }
        }
        telemetry.addLine(message);
        telemetry.update();
    }

    /** Plans the next reference from everything learned so far, and saves both. */
    private void learn(ShooterRun newLearned, String success) {
        learned = newLearned;
        peakWeight = ShapingConfig.PEAK_WEIGHT;
        slowWeight = ShapingConfig.SLOW_WEIGHT;
        plan = ReferenceShaper.shape(model, learned, peakWeight, slowWeight);
        try {
            learned.save(ShapingRig.LEARNED_FILE);
            plan.save(ShapingRig.REFERENCE_FILE);
            message = success;
        } catch (IOException e) {
            message = "SAVE FAILED: " + e.getMessage();
        }
    }

    @Override
    protected ShooterRun newRun() {
        return plan == null ? null : plan.copySettings();
    }

    @Override
    protected double referenceAt(ShooterRun run, double t) {
        return plan.referenceAt(t);
    }

    @Override
    protected void runFinished(ShooterRun run) {
        attempts.add(run);
        drawAttempts();
        previousLearned = learned;
        double rate = Math.max(0, Math.min(1, ShapingConfig.LEARNING_RATE));
        learn(learned.blend(run, rate), "Reference improved. Load 4 balls and fire again");
        try {
            run.save(ShapingRig.SHAPED_RUN_FILE);
        } catch (IOException e) {
            message = "SAVE FAILED: " + e.getMessage();
        }
    }

    @Override
    protected void updateIdle(boolean y, boolean dpadDown) {
        if (y && previousLearned != null) {
            attempts.remove(attempts.size() - 1);
            learn(previousLearned, "Last attempt undone");
            previousLearned = null;
            drawAttempts();
        } else if (dpadDown && baseline != null) {
            attempts.clear();
            previousLearned = null;
            learn(baseline, "Started over from the baseline");
        } else if (plan != null && (peakWeight != ShapingConfig.PEAK_WEIGHT
                || slowWeight != ShapingConfig.SLOW_WEIGHT)) {
            learn(learned, "Reference replanned with the new weights");
        }
    }

    private void drawAttempts() {
        if (attempts.isEmpty()) return;
        rig.drawChart(attempts, attempts.get(attempts.size() - 1),
                "attempt " + attempts.size(), baseline);
    }

    @Override
    protected boolean plotReplay(double t) {
        if (attempts.isEmpty() || t > baseline.duration()) return false;
        if (t == 0) drawAttempts(); // For browsers opened after the run
        ShooterRun latest = attempts.get(attempts.size() - 1);
        double velocity = latest.averageVelocityAt(t);
        rig.plot("baseline", baseline.averageVelocityAt(t), "reference", latest.referenceAt(t),
                "velocity", velocity,
                "power_x1000", latest.power(latest.referenceAt(t), velocity) * 1000);
        return true;
    }

    @Override
    protected void showResults() {
        if (plan == null) return;
        telemetry.addLine("Y: undo last attempt (jam or missed ball)");
        telemetry.addLine("D-pad down: start over from the baseline");
        telemetry.addData("Target", "%.0f ticks/s", baseline.target);
        showVelocity("Baseline", baseline);
        if (attempts.isEmpty()) return;
        showVelocity("Attempt " + attempts.size(), attempts.get(attempts.size() - 1));

        StringBuilder errors = new StringBuilder("baseline ");
        StringBuilder lowest = new StringBuilder("baseline ");
        errors.append(Math.round(baseline.firingError()));
        lowest.append(Math.round(baseline.firingVelocity()[1]));
        for (ShooterRun attempt : attempts) {
            errors.append(", ").append(Math.round(attempt.firingError()));
            lowest.append(", ").append(Math.round(attempt.firingVelocity()[1]));
        }
        telemetry.addData("Average error by attempt", errors);
        telemetry.addData("Lowest speed by attempt", lowest);
    }
}
