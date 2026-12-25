package org.firstinspires.ftc.teamcode.shaping;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

/**
 * Step 1: steps the flywheel from rest to full power and fits a first order model to the velocity.
 * Dashboard graphs: velocity (measured), model (fit, during replay) and power_x1000 (input).
 */
@TeleOp(name = "Shooter 1: System ID", group = "Shooter Shaping")
public class ShooterSystemID extends OpMode {
    private enum State { IDLE, STEP, REPLAY }

    private final ElapsedTime timer = new ElapsedTime();
    private final List<double[]> samples = new ArrayList<>(); // {time, velocity}
    private ShapingRig rig;
    private ShooterModel model;
    private State state = State.IDLE;
    private double stepPower, stepSeconds, voltage;
    private String message = "Remove all balls from the robot";

    @Override
    public void init() {
        rig = new ShapingRig(hardwareMap);
        telemetry.addLine("Ready. Open FTC Dashboard and graph velocity, model, power_x1000");
        telemetry.update();
    }

    @Override
    public void start() {
        gamepad1.resetEdgeDetection();
    }

    @Override
    public void loop() {
        double velocity = rig.getVelocity();
        boolean a = gamepad1.aWasPressed() && !gamepad1.start; // Start + A only pairs the gamepad
        boolean b = gamepad1.bWasPressed();
        boolean x = gamepad1.xWasPressed();

        if (b && state != State.IDLE) {
            rig.stop();
            state = State.IDLE;
            message = "Stopped";
        }

        switch (state) {
            case IDLE:
                rig.plot("velocity", velocity, "power_x1000", 0);
                if (a && Math.abs(velocity) > 20) {
                    message = "Wait for the wheel to stop, then press A again";
                } else if (a) {
                    startStep();
                } else if (x && model != null) {
                    timer.reset();
                    state = State.REPLAY;
                }
                break;

            case STEP:
                double t = timer.seconds();
                samples.add(new double[]{t, velocity});
                rig.plot("velocity", velocity, "power_x1000", stepPower * 1000);
                if (t >= stepSeconds) finishStep();
                break;

            case REPLAY:
                replay(timer.seconds());
                break;
        }

        telemetry.addData("State", state);
        telemetry.addLine(message);
        telemetry.addData("Velocity", "%.0f ticks/s", velocity);
        if (model != null) {
            telemetry.addLine();
            telemetry.addData("Model", "%.0f / (%.3f s + 1)", model.gain, model.tau);
            telemetry.addData("Time constant", "%.3f s", model.tau);
            telemetry.addData("Velocity at full power", "%.0f ticks/s", model.gain);
            telemetry.addData("Delay", "%.3f s", model.delay);
            telemetry.addData("Fit R^2 (want > 0.98)", "%.4f", model.rSquared);
            telemetry.addData("Battery before step", "%.2f V", voltage);
        }
        telemetry.addLine();
        telemetry.addLine("A: run step    B: stop    X: replay measured vs model");
        telemetry.update();
    }

    private void startStep() {
        stepPower = Math.max(0.1, Math.min(1, ShapingConfig.STEP_POWER));
        stepSeconds = ShapingConfig.STEP_SECONDS;
        voltage = rig.getBatteryVoltage();
        samples.clear();
        model = null;
        message = "Spinning up";
        rig.setShooterPower(stepPower);
        timer.reset();
        state = State.STEP;
    }

    private void finishStep() {
        rig.stop();
        state = State.IDLE;
        try {
            model = ShooterModel.fit(samples, stepPower);
            if (stepSeconds < 4 * model.tau) {
                message = "NOT SAVED: wheel was still speeding up. Raise STEP_SECONDS to at least "
                        + (int) Math.ceil(5 * model.tau) + " and repeat";
                return;
            }
            model.save(ShapingFiles.MODEL);
            for (int balls = 1; balls <= ShapingFiles.MAX_BALLS; balls++) {
                ShapingFiles.deleteLearning(balls); // It was made from the old model
            }
            message = "Saved. Next: Shooter 2: Baseline";
            timer.reset();
            state = State.REPLAY;
        } catch (IllegalArgumentException | IOException e) {
            message = "FAILED: " + e.getMessage();
        }
    }

    /** Plays the step back in real time so the graph shows the measurement and the fit together. */
    private void replay(double t) {
        double[] sample = samples.get(0);
        for (double[] s : samples) {
            if (s[0] > t) break;
            sample = s;
        }
        rig.plot("velocity", sample[1], "model", model.stepResponse(stepPower, t),
                "power_x1000", stepPower * 1000);
        if (t >= stepSeconds) state = State.IDLE;
    }

    @Override
    public void stop() {
        if (rig != null) rig.stop();
    }
}
