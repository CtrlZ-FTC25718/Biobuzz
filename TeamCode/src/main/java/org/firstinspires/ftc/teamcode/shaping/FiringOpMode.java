package org.firstinspires.ftc.teamcode.shaping;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Loads 1 to 4 balls, spins up, then feeds them all while recording the wheel velocity.
 * Steps 2 and 3 share this so that both runs happen in exactly the same way.
 */
abstract class FiringOpMode extends OpMode {
    protected enum State { IDLE, LOADING, SPIN_UP, RUN, REPLAY }

    /** Balls fired per run. Static so that step 3 starts with the count used in step 2. */
    protected static int balls = ShapingFiles.MAX_BALLS;

    protected ShapingRig rig;
    protected State state = State.IDLE;
    protected String message = "";

    private final ElapsedTime timer = new ElapsedTime();
    private ShooterRun run;
    private double feedSeconds;
    private double steadyVelocity, steadySince;
    private double notLoadedAt; // Last time too few balls were seen while loading

    /** Loads the results for the new ball count. Also called once during init. */
    protected abstract void ballsChanged();

    /** Empty run holding the settings to use, or null if this step can't run yet. */
    protected abstract ShooterRun newRun();

    /** Reference velocity at time t of the run. */
    protected abstract double referenceAt(ShooterRun run, double t);

    protected abstract void runFinished(ShooterRun run);

    /** Plots everything recorded at time t of the run. Returns false if there is nothing to plot. */
    protected abstract boolean plotReplay(double t);

    /** Handles extra buttons while idle. */
    protected abstract void updateIdle(boolean y, boolean dpadUp, boolean dpadDown);

    protected abstract void showResults();

    @Override
    public void init() {
        rig = new ShapingRig(hardwareMap);
        ballsChanged();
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
        boolean up = gamepad1.dpadUpWasPressed();
        boolean down = gamepad1.dpadDownWasPressed();
        boolean fewer = gamepad1.dpadLeftWasPressed();
        boolean more = gamepad1.dpadRightWasPressed();
        double t = timer.seconds();

        if (b && state != State.IDLE) {
            rig.stop();
            state = State.IDLE;
            message = "Stopped, nothing saved";
        }

        String prompt = "";
        switch (state) {
            case IDLE:
                prompt = "D-pad left/right: ball count    RB: load    A: spin up    X: replay";
                if (fewer && balls > 1) {
                    balls--;
                    ballsChanged();
                } else if (more && balls < ShapingFiles.MAX_BALLS) {
                    balls++;
                    ballsChanged();
                } else if (load) {
                    rig.setFeed(ShapingConfig.LOAD_FEEDER_POWER, true);
                    message = "";
                    timer.reset();
                    notLoadedAt = 0;
                    state = State.LOADING;
                } else if (a) {
                    spinUp();
                } else if (x && plotReplay(0)) {
                    timer.reset();
                    state = State.REPLAY;
                } else {
                    updateIdle(y, up, down);
                }
                break;

            case LOADING:
                prompt = "Loading, stops at " + ballsText() + "    RB: stop loading";
                int loaded = rig.updateBallCount();
                telemetry.addData("Loaded", "%d of %d", loaded, balls);
                if (loaded < balls) notLoadedAt = t;
                // A ball also blocks sensors on its way through, so wait until it has settled
                if (load || t - notLoadedAt > ShapingConfig.LOAD_SETTLE_SECONDS) {
                    rig.setFeed(0, false);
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
                int seen = rig.updateBallCount();
                if (seen != balls) {
                    telemetry.addLine("CHECK: set to " + ballsText() + " but the sensors see " + seen);
                }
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

        telemetry.addData("Shot type", ballsText());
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
        rig.setFeed(feeding ? run.feederPower : 0, false); // Front intake off so no new balls enter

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

    protected static String ballsText() {
        return balls == 1 ? "1 ball" : balls + " balls";
    }

    protected void showVelocity(String name, ShooterRun shown) {
        double[] v = shown.firingVelocity();
        telemetry.addData(name + " while firing", "average %.0f, lowest %.0f, highest %.0f",
                v[0], v[1], v[2]);
    }

    @Override
    public void stop() {
        if (rig != null) rig.stop();
    }
}
