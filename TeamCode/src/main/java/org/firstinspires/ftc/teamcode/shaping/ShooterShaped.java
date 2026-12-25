package org.firstinspires.ftc.teamcode.shaping;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

/**
 * Step 3: fires 1 to 4 balls with a shaped reference, and improves the reference after every attempt.
 *
 * The first reference is planned from the model and the baseline. Each attempt is then blended into
 * what was learned so far, and the next reference is planned from that. Progress is saved, so it
 * continues after a restart. Each ball count is learned separately.
 *
 * D-pad up copies the latest attempt's reference to the one matches use (see ShapedShots).
 *
 * Dashboard Field view: chart of the latest attempt, earlier attempts and the baseline.
 * Dashboard graphs: reference, velocity, power_x1000 live, plus baseline in replay.
 */
@TeleOp(name = "Shooter 3: Shaped", group = "Shooter Shaping")
public class ShooterShaped extends FiringOpMode {
    private final List<ShooterRun> attempts = new ArrayList<>(); // Since this OpMode started
    private ShooterModel model;
    private ShooterRun baseline;
    private ShooterRun learned;         // Baseline blended with every attempt
    private ShooterRun previousLearned; // Before the latest attempt, or null if it can't be undone
    private ShooterRun plan;            // Reference for the next attempt
    private double peakWeight, slowWeight; // Settings used for the plan
    private ShooterRun lastAttempt;     // Also from before a restart, unlike attempts
    private boolean savedForMatches;

    @Override
    public void init() {
        try {
            model = ShooterModel.load(ShapingFiles.MODEL);
        } catch (IOException e) {
            model = null;
        }
        super.init();
        telemetry.addLine(ballsText() + ": " + message);
        telemetry.update();
    }

    @Override
    protected void ballsChanged() {
        attempts.clear();
        baseline = learned = previousLearned = plan = lastAttempt = null;
        savedForMatches = ShapingFiles.match(balls).exists();
        if (model == null) {
            message = "Run Shooter 1: System ID first";
            return;
        }
        try {
            baseline = ShooterRun.load(ShapingFiles.baseline(balls));
        } catch (IOException e) {
            message = "Run Shooter 2: Baseline with " + ballsText() + " first";
            return;
        }
        try {
            lastAttempt = ShooterRun.load(ShapingFiles.shapedRun(balls));
        } catch (IOException e) {
            lastAttempt = null; // None fired yet
        }
        try {
            learn(ShooterRun.load(ShapingFiles.learned(balls)), "Continuing from earlier attempts");
        } catch (IOException e) {
            learn(baseline, "Reference built from the baseline");
        }
    }

    /** Plans the next reference from everything learned so far, and saves both. */
    private void learn(ShooterRun newLearned, String success) {
        learned = newLearned;
        peakWeight = ShapingConfig.PEAK_WEIGHT;
        slowWeight = ShapingConfig.SLOW_WEIGHT;
        plan = ReferenceShaper.shape(model, learned, peakWeight, slowWeight);
        try {
            learned.save(ShapingFiles.learned(balls));
            plan.save(ShapingFiles.reference(balls));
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
        lastAttempt = run;
        drawAttempts();
        previousLearned = learned;
        double rate = Math.max(0, Math.min(1, ShapingConfig.LEARNING_RATE));
        learn(learned.blend(run, rate), "Reference improved. Load " + ballsText()
                + " and fire again, or D-pad up to use this attempt in matches");
        try {
            run.save(ShapingFiles.shapedRun(balls));
        } catch (IOException e) {
            message = "SAVE FAILED: " + e.getMessage();
        }
    }

    @Override
    protected void updateIdle(boolean y, boolean dpadUp, boolean dpadDown) {
        if (dpadUp && lastAttempt != null) {
            try {
                lastAttempt.save(ShapingFiles.match(balls));
                savedForMatches = true;
                message = "Matches will now use this attempt for " + ballsText();
            } catch (IOException e) {
                message = "SAVE FAILED: " + e.getMessage();
            }
        } else if (y && previousLearned != null) {
            attempts.remove(attempts.size() - 1);
            learn(previousLearned, "Last attempt undone");
            previousLearned = null;
            lastAttempt = null; // Must not be used in matches
            ShapingFiles.shapedRun(balls).delete();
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
                ballsText() + ", attempt " + attempts.size(), baseline);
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
        telemetry.addData("Saved for matches", savedForMatches ? "yes" : "no");
        if (plan == null) return;
        if (lastAttempt != null) telemetry.addLine("D-pad up: use the latest attempt in matches");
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
