package org.firstinspires.ftc.teamcode.shaping;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

/**
 * Step 2: fires 1 to 4 balls with a constant reference and records how the velocity drops. Repeating
 * this and averaging the runs removes encoder noise, which can otherwise hide the drops.
 * Each ball count has its own baseline.
 * Dashboard Field view: chart of every run and their average.
 * Dashboard graphs: reference, velocity, power_x1000 (estimated) and feeder_x1000.
 */
@TeleOp(name = "Shooter 2: Baseline", group = "Shooter Shaping")
public class ShooterBaseline extends FiringOpMode {
    private final List<ShooterRun> runs = new ArrayList<>();
    private ShooterRun average;

    @Override
    public void init() {
        super.init();
        telemetry.addLine("Ready. Open FTC Dashboard with the Field view for the chart,");
        telemetry.addLine("and graph reference, velocity, power_x1000");
        telemetry.update();
    }

    @Override
    protected void ballsChanged() {
        runs.clear();
        average = null;
        message = ShapingFiles.baseline(balls).exists()
                ? "A baseline is already saved for " + ballsText() + ". Firing replaces it"
                : "No baseline yet for " + ballsText();
    }

    @Override
    protected ShooterRun newRun() {
        return new ShooterRun(ShapingConfig.TARGET_VELOCITY, ShapingConfig.P, ShapingConfig.F,
                ShapingConfig.FEEDER_POWER, ShapingConfig.PRE_FEED_SECONDS);
    }

    @Override
    protected double referenceAt(ShooterRun run, double t) {
        return run.target;
    }

    @Override
    protected void runFinished(ShooterRun run) {
        String note = "";
        if (!runs.isEmpty() && !run.sameSettings(runs.get(0))) {
            runs.clear();
            note = "Settings changed, so earlier runs were dropped. ";
        }
        runs.add(run);
        update(note);
    }

    @Override
    protected void updateIdle(boolean y, boolean dpadUp, boolean dpadDown) {
        if (y && !runs.isEmpty()) {
            runs.remove(runs.size() - 1);
            update("Last run removed. ");
        }
    }

    /** Averages and saves the runs recorded so far. */
    private void update(String note) {
        ShapingFiles.deleteLearning(balls); // It was made from the old baseline
        if (runs.isEmpty()) {
            average = null;
            ShapingFiles.baseline(balls).delete();
            message = note + "No baseline saved";
            return;
        }
        average = ShooterRun.average(runs);
        drawRuns();
        try {
            average.save(ShapingFiles.baseline(balls));
            message = note + "Average saved. " + (runs.size() < ShapingConfig.BASELINE_RUNS
                    ? "Load " + ballsText() + " and repeat"
                    : "Next: another ball count, or Shooter 3: Shaped");
        } catch (IOException e) {
            message = "SAVE FAILED: " + e.getMessage();
        }
    }

    private void drawRuns() {
        rig.drawChart(runs, average, ballsText() + ", average of " + runs.size(), null);
    }

    @Override
    protected boolean plotReplay(double t) {
        if (average == null || t > average.duration()) return false;
        if (t == 0) drawRuns(); // For browsers opened after the run
        double reference = average.referenceAt(t), velocity = average.averageVelocityAt(t);
        rig.plot("reference", reference, "velocity", velocity,
                "power_x1000", average.power(reference, velocity) * 1000);
        return true;
    }

    @Override
    protected void showResults() {
        telemetry.addData("Baseline runs", "%d of %d", runs.size(), ShapingConfig.BASELINE_RUNS);
        if (average == null) return;
        telemetry.addLine("Y: remove the last run (jam or missed ball)");
        telemetry.addData("Target", "%.0f ticks/s", average.target);
        showVelocity("Baseline", average);
    }
}
