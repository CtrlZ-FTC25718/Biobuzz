package org.firstinspires.ftc.teamcode.shaping;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;
import java.util.Locale;

/**
 * Loads four balls, spins up, then feeds them all while recording the wheel velocity.
 * Steps 2 and 3 share this so that both runs happen in exactly the same way.
 */
abstract class FourBallOpMode extends OpMode {
    protected enum State { IDLE, LOADING, SPIN_UP, RUN, REPLAY }

    protected static final int BALLS = ShooterRun.BALLS;

    protected ShapingRig rig;
    protected State state = State.IDLE;
    protected String message = "";

    private final ElapsedTime timer = new ElapsedTime();
    private ShooterRun run;
    private double feedSeconds;
    private double steadyVelocity, steadySince;

    /** Empty run holding the settings to use, or null if this step can't run yet. */
    protected abstract ShooterRun newRun();

    /** Reference velocity at time t of the run. */
    protected abstract double referenceAt(ShooterRun run, double t);

    protected abstract void runFinished(ShooterRun run);

    /** Plots everything recorded at time t of the run. Returns false if there is nothing to plot. */
    protected abstract boolean plotReplay(double t);

    /** Handles extra buttons while idle. */
    protected abstract void updateIdle(boolean y, boolean dpadDown);

    protected abstract void showResults();

    @Override
    public void init() {
        rig = new ShapingRig(hardwareMap);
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
        boolean load = gamepad1.rightBumperWasPressed();
        boolean y = gamepad1.yWasPressed();
        boolean down = gamepad1.dpadDownWasPressed();
        double t = timer.seconds();

        if (b && state != State.IDLE) {
            rig.stop();
            state = State.IDLE;
            message = "Stopped, nothing saved";
        }

        String prompt = "";
        switch (state) {
            case IDLE:
                prompt = "RB: load balls    A: spin up    X: replay graphs";
                if (load) {
                    rig.setFeed(ShapingConfig.LOAD_FEEDER_POWER);
                    message = "";
                    state = State.LOADING;
                } else if (a) {
                    spinUp();
                } else if (x && plotReplay(0)) {
                    timer.reset();
                    state = State.REPLAY;
                } else {
                    updateIdle(y, down);
                }
                break;

            case LOADING:
                prompt = "Loading, stops at " + BALLS + " balls    RB: stop loading";
                int balls = rig.updateBallCount();
                telemetry.addData("Balls", "%d / %d", balls, BALLS);
                if (load || balls >= BALLS) {
                    rig.setFeed(0);
                    state = State.IDLE;
                }
                break;

            case SPIN_UP:
                if (Math.abs(velocity - steadyVelocity) > 40) {
                    steadyVelocity = velocity;
                    steadySince = t;
                }
                boolean ready = t - steadySince > 0.5
                        && Math.abs(velocity - run.target) < ShapingConfig.READY_TOLERANCE;
                prompt = ready ? ">>> READY. A: FIRE ALL BALLS <<<    B: stop"
                        : "Spinning up, please wait    B: stop";
                rig.plot("reference", run.target, "velocity", velocity);
                if (a && ready) {
                    feedSeconds = ShapingConfig.FEED_SECONDS;
                    timer.reset();
                    state = State.RUN;
                }
                break;

            case RUN:
                prompt = "Firing    B: stop";
                record(t, velocity);
                break;

            case REPLAY:
                prompt = "Replaying to Dashboard    B: stop";
                if (!plotReplay(t)) state = State.IDLE;
                break;
        }

        telemetry.addData("State", state);
        telemetry.addLine(prompt);
        telemetry.addLine(message);
        telemetry.addData("Velocity", "%.0f ticks/s", velocity);
        telemetry.addLine();
        if (state != State.RUN) showResults(); // Too slow to do while sampling
        telemetry.update();
    }

    private void spinUp() {
        run = newRun();
        if (run == null) return;
        message = "";
        rig.startVelocityControl(run.p, run.f);
        rig.setShooterVelocity(run.target);
        steadyVelocity = 0;
        steadySince = 0;
        timer.reset();
        state = State.SPIN_UP;
    }

    private void record(double t, double velocity) {
        double reference = referenceAt(run, t);
        rig.setShooterVelocity(reference);
        boolean feeding = t >= run.feedStart;
        rig.setFeed(feeding ? run.feederPower : 0);

        run.add(t, reference, velocity);
        rig.plot("reference", reference, "velocity", velocity,
                "power_x1000", run.power(reference, velocity) * 1000,
                "feeder_x1000", feeding ? run.feederPower * 1000 : 0);

        if (t >= run.feedStart + feedSeconds) {
            rig.stop();
            state = State.IDLE;
            runFinished(run);
        }
    }

    protected void showShots(String name, List<ShooterRun.Shot> shots) {
        StringBuilder text = new StringBuilder();
        for (ShooterRun.Shot shot : shots) {
            text.append(String.format(Locale.US, "%.0f (%.2fs)  ", shot.velocity, shot.startTime));
        }
        telemetry.addData(name + " shot speeds", text);
        telemetry.addData(name + " spread", "%.0f ticks/s", ShooterRun.spread(shots));
    }

    @Override
    public void stop() {
        if (rig != null) rig.stop();
    }
}
