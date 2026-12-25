package org.firstinspires.ftc.teamcode.shaping;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.io.IOException;
import java.util.List;

/**
 * Step 2: fires four balls with a constant reference and records how the velocity drops.
 * Dashboard graphs: reference, velocity, power_x1000 (estimated) and feeder_x1000 live. Replay adds
 * velocity_avg and shot, which dips from the target to the shot speed while a shot was detected.
 * After a run the Dashboard Field view shows the whole run with the detected shots marked.
 */
@TeleOp(name = "Shooter 2: Baseline", group = "Shooter Shaping")
public class ShooterBaseline extends FourBallOpMode {
    private ShooterRun baseline;
    private List<ShooterRun.Shot> shots;
    private double shotDrop; // Setting used to find the shots

    @Override
    public void init() {
        super.init();
        telemetry.addLine("Ready. Open FTC Dashboard and graph reference, velocity, power_x1000");
        telemetry.addLine("Add the Field view to check the detected shots after a run");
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
        findShots();
        if (shots.size() == BALLS) {
            save();
        } else {
            message = "NOT SAVED: found " + shots.size() + " shots, not " + BALLS
                    + ". Check the graph, then repeat, change SHOT_DROP, or press Y to save anyway";
        }
    }

    private void findShots() {
        shotDrop = ShapingConfig.SHOT_DROP;
        shots = baseline.findShots(shotDrop);
        rig.drawShots(baseline, shots);
    }

    @Override
    protected void updateIdle(boolean y, boolean dpadDown) {
        // Lets SHOT_DROP be adjusted in Dashboard while watching the chart
        if (baseline != null && shotDrop != ShapingConfig.SHOT_DROP) findShots();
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
        if (t == 0) rig.drawShots(baseline, shots); // Replay starting: redraw for newly opened browsers
        double reference = baseline.referenceAt(t), velocity = baseline.velocityAt(t);
        double shotVelocity = baseline.target;
        for (ShooterRun.Shot shot : shots) {
            if (t >= shot.startTime && t <= shot.endTime) shotVelocity = shot.velocity;
        }
        rig.plot("reference", reference, "velocity", velocity,
                "velocity_avg", baseline.averageVelocityAt(t), "shot", shotVelocity,
                "power_x1000", baseline.power(reference, velocity) * 1000);
        return true;
    }

    @Override
    protected void showResults() {
        telemetry.addData("Target", "%.0f ticks/s", ShapingConfig.TARGET_VELOCITY);
        if (baseline != null) showShots("Baseline", shots);
    }
}
