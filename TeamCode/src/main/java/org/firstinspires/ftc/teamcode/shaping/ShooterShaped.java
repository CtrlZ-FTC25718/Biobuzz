package org.firstinspires.ftc.teamcode.shaping;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

/**
 * Step 3: fires four balls with a reference shaped from the model and the baseline, then compares.
 * Repeated runs with the same reference are averaged, like the baseline.
 * Dashboard Field view: chart of the shaped runs and the baseline.
 * Dashboard graphs: reference, velocity, power_x1000 live, plus baseline and predicted in replay.
 */
@TeleOp(name = "Shooter 3: Shaped", group = "Shooter Shaping")
public class ShooterShaped extends FourBallOpMode {
    private final List<ShooterRun> runs = new ArrayList<>(); // Runs made with the current plan
    private ShooterModel model;
    private ShooterRun baseline;
    private ShooterRun plan; // Shaped reference and predicted velocity
    private ShooterRun average;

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
                plan = ShooterRun.load(ShapingRig.REFERENCE_FILE);
                message = "Loaded the saved reference";
            } catch (IOException e) {
                shape(baseline, "Reference built from the baseline");
            }
        }
        telemetry.addLine(message);
        telemetry.update();
    }

    private void shape(ShooterRun source, String success) {
        plan = ReferenceShaper.shape(model, source, baseline.target,
                baseline.target * Math.min(1, ShapingConfig.MIN_SPEED_FRACTION),
                ShapingConfig.MAX_SPREAD);
        runs.clear();
        average = null;
        try {
            plan.save(ShapingRig.REFERENCE_FILE);
            message = success;
        } catch (IOException e) {
            message = "Reference made but not saved: " + e.getMessage();
        }
    }

    @Override
    protected ShooterRun newRun() {
        return plan == null ? null : plan.copySettings(plan.target);
    }

    @Override
    protected double referenceAt(ShooterRun run, double t) {
        return plan.referenceAt(t);
    }

    @Override
    protected void runFinished(ShooterRun run) {
        runs.add(run);
        average = ShooterRun.average(runs);
        rig.drawChart(runs, average, baseline);
        message = "Done. Repeat to average more runs, or Y to refine the reference";
        try {
            average.save(ShapingRig.SHAPED_RUN_FILE);
        } catch (IOException e) {
            message = "SAVE FAILED: " + e.getMessage();
        }
    }

    @Override
    protected void updateIdle(boolean y, boolean dpadDown) {
        if (y && average != null) {
            shape(average, "Reference refined from " + runs.size() + " run(s). Fire again to test it");
        } else if (dpadDown && baseline != null) {
            shape(baseline, "Reference rebuilt from the baseline");
        }
    }

    @Override
    protected boolean plotReplay(double t) {
        if (plan == null || t > baseline.duration()) return false;
        if (t == 0 && average != null) rig.drawChart(runs, average, baseline);
        rig.plot("baseline", baseline.averageVelocityAt(t), "reference", plan.referenceAt(t),
                "predicted", plan.averageVelocityAt(t));
        if (average != null) {
            double velocity = average.averageVelocityAt(t);
            rig.plot("velocity", velocity,
                    "power_x1000", average.power(average.referenceAt(t), velocity) * 1000);
        }
        return true;
    }

    @Override
    protected void showResults() {
        if (plan == null) return;
        telemetry.addLine("Y: refine from these runs    D-pad down: rebuild from baseline");
        telemetry.addData("Holding", "%.0f of %.0f ticks/s", plan.target, baseline.target);
        if (plan.target < baseline.target - 1) {
            telemetry.addLine("Lowered: the motor can't recover to the full target between balls");
        }
        showVelocity("Baseline", baseline);
        if (average != null) showVelocity("Shaped (" + runs.size() + " runs)", average);
    }
}
