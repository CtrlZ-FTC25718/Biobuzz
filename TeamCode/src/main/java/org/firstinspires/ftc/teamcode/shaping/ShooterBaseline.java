package org.firstinspires.ftc.teamcode.shaping;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.io.IOException;

/**
 * Step 2: fires four balls with a constant reference and records how the velocity drops.
 * Dashboard graphs: reference, velocity, power_x1000 (estimated) and feeder_x1000.
 */
@TeleOp(name = "Shooter 2: Baseline", group = "Shooter Shaping")
public class ShooterBaseline extends FourBallOpMode {
    private ShooterRun baseline;

    @Override
    public void init() {
        super.init();
        telemetry.addLine("Ready. Open FTC Dashboard and graph reference, velocity, power_x1000");
        telemetry.update();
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
        baseline = run;
        int shots = run.findShots(ShapingConfig.SHOT_DROP).size();
        if (shots == BALLS) {
            save();
        } else {
            message = "NOT SAVED: found " + shots + " shots, not " + BALLS
                    + ". Check the graph, then repeat, change SHOT_DROP, or press Y to save anyway";
        }
    }

    @Override
    protected void updateIdle(boolean y, boolean dpadDown) {
        if (y && baseline != null) save();
    }

    private void save() {
        try {
            baseline.save(ShapingRig.BASELINE_FILE);
            ShapingRig.REFERENCE_FILE.delete(); // It was made from the old baseline
            message = "Saved. Next: Shooter 3: Shaped";
        } catch (IOException e) {
            message = "SAVE FAILED: " + e.getMessage();
        }
    }

    @Override
    protected boolean plotReplay(double t) {
        if (baseline == null || t > baseline.duration()) return false;
        double reference = baseline.referenceAt(t), velocity = baseline.velocityAt(t);
        rig.plot("reference", reference, "velocity", velocity,
                "power_x1000", baseline.power(reference, velocity) * 1000);
        return true;
    }

    @Override
    protected void showResults() {
        telemetry.addData("Target", "%.0f ticks/s", ShapingConfig.TARGET_VELOCITY);
        if (baseline != null) {
            showShots("Baseline", baseline.findShots(ShapingConfig.SHOT_DROP));
        }
    }
}
