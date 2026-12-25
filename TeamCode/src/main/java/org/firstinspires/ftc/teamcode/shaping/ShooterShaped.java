package org.firstinspires.ftc.teamcode.shaping;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.io.IOException;
import java.util.List;

/**
 * Step 3: fires four balls with a reference shaped from the model and the baseline, then compares.
 * Dashboard graphs: reference, velocity, power_x1000 live, plus baseline and predicted in replay.
 */
@TeleOp(name = "Shooter 3: Shaped", group = "Shooter Shaping")
public class ShooterShaped extends FourBallOpMode {
    private ShooterModel model;
    private ShooterRun baseline;
    private ShooterRun plan;     // Shaped reference and predicted velocity
    private ShooterRun lastPlan; // The plan that lastRun used
    private ShooterRun lastRun;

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
        try {
            plan = ReferenceShaper.shape(model, source, baseline.target,
                    baseline.target * Math.min(1, ShapingConfig.MIN_SPEED_FRACTION),
                    baseline.findShots(ShapingConfig.SHOT_DROP), ShapingConfig.MAX_SPREAD);
            message = success;
            plan.save(ShapingRig.REFERENCE_FILE);
        } catch (IllegalArgumentException e) {
            message = "SHAPING FAILED: " + e.getMessage();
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
        lastRun = run;
        lastPlan = plan;
        message = "Done. X: compare with baseline    Y: refine using this run";
        try {
            run.save(ShapingRig.SHAPED_RUN_FILE);
        } catch (IOException e) {
            message = "SAVE FAILED: " + e.getMessage();
        }
    }

    @Override
    protected void updateIdle(boolean y, boolean dpadDown) {
        if (y && lastRun != null) {
            shape(lastRun, "Reference refined from the last run");
        } else if (dpadDown && baseline != null) {
            shape(baseline, "Reference rebuilt from the baseline");
        }
    }

    @Override
    protected boolean plotReplay(double t) {
        if (plan == null || t > baseline.duration()) return false;
        ShooterRun shownPlan = lastRun == null ? plan : lastPlan;
        rig.plot("baseline", baseline.velocityAt(t), "reference", shownPlan.referenceAt(t),
                "predicted", shownPlan.velocityAt(t));
        if (lastRun != null) {
            rig.plot("velocity", lastRun.velocityAt(t), "power_x1000",
                    lastRun.power(lastRun.referenceAt(t), lastRun.velocityAt(t)) * 1000);
        }
        return true;
    }

    @Override
    protected void showResults() {
        if (plan == null) return;
        telemetry.addLine("Y: refine from last run    D-pad down: rebuild from baseline");
        telemetry.addData("Holding", "%.0f of %.0f ticks/s", plan.target, baseline.target);
        if (plan.target < baseline.target - 1) {
            telemetry.addLine("Lowered: the motor can't recover to the full target between balls");
        }
        List<ShooterRun.Shot> shots = baseline.findShots(ShapingConfig.SHOT_DROP);
        showShots("Baseline", shots);
        if (lastRun != null) showShots("Shaped", lastRun.shotsAt(shots));
    }
}
