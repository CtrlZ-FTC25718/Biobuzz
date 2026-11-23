package org.firstinspires.ftc.teamcode;

import java.util.List;
import static org.firstinspires.ftc.teamcode.TurretConstants.*;

/**
 * Frame-driven AprilTag alignment and Axon position commands.
 * @author Ariel Fu
 * @version 1.1
 */
public final class TurretAligner {
    /** Camera translation in FTC axes. Right and forward must use the same distance unit. */
    public static final class Tag {
        public final int id;
        public final double right, forward;

        public Tag(int id, double right, double forward) {
            this.id = id;
            this.right = right;
            this.forward = forward;
        }
    }

    /** Latest loop telemetry. Pedro x/y use follower units and heading is in radians. */
    public static final class State {
        public long loopNs;
        public double loopSeconds, batteryVolts, x, y, headingRad, turretDeg;
        public double rawBearingDeg = Double.NaN, filteredBearingDeg = Double.NaN;
        public int tagId = -1;
        public boolean tracking;
    }

    private final State state = new State();
    private long lastFrameNs, lastLoopNs;
    private double command, integral, rate, gearAngle, cameraStageOne;
    private int targetId = -1;

    /** Returns a read-only-by-convention view of the current loop telemetry. */
    public State state() { return state; }

    /** Returns the absolute turret position demand in degrees from neutral. */
    public double commandDeg() { return command; }

    /** Returns the commanded servo shaft angle in degrees from servo neutral. */
    public double shaftTargetDeg() { return command * GEAR_RATIO; }

    /** Returns the Axon's normalized position demand for the specified servo. */
    public double servoPosition(boolean left) {
        double zero = left ? LEFT_ZERO : RIGHT_ZERO;
        double sign = left ? LEFT_SIGN : RIGHT_SIGN;
        return clamp(zero + sign * shaftTargetDeg() / SHAFT_DEG_PER_PWM, PWM_MIN, PWM_MAX);
    }

    /** Selects a usable detection by priority. */
    public static Tag select(List<Tag> tags, int[] ids) {
        for (int id : ids) {
            for (Tag tag : tags) {
                if (tag.id == id && tag.forward > 0 && Double.isFinite(bearingDeg(tag))) return tag;
            }
        }
        return null;
    }

    /** Returns horizontal line-of-sight bearing in degrees, positive to camera right. */
    public static double bearingDeg(Tag tag) {
        if (!Double.isFinite(tag.right) || !Double.isFinite(tag.forward)) return Double.NaN;
        return Math.toDegrees(Math.atan2(tag.right, tag.forward));
    }

    /** Records measurements and advances the servo/backlash estimate once per robot loop. */
    public void measure(long nowNs, double voltage, double x, double y,
                        double headingRad, double measuredTurretDeg) {
        state.loopNs = nowNs;
        state.loopSeconds = lastLoopNs == 0 ? 0 : (nowNs - lastLoopNs) * SECONDS_PER_NS;
        lastLoopNs = nowNs;
        state.batteryVolts = voltage;
        recordPose(x, y, headingRad);
        estimate(measuredTurretDeg);
    }

    private void recordPose(double x, double y, double headingRad) {
        state.x = x;
        state.y = y;
        state.headingRad = headingRad;
    }

    /** Applies a manual turret increment and resets vision tracking for reacquisition. */
    public void nudge(double degrees) {
        command = clamp(command + degrees, limit(false), limit(true));
        loseTarget();
    }

    /** Holds the last position when frames stop arriving. */
    public void expire(long nowNs) {
        if (ageSeconds(nowNs, lastFrameNs) > MAX_FRAME_AGE_S) loseTarget();
    }

    /**
     * Consumes a new camera frame. A fresh empty frame immediately suspends control.
     * @return true when a new command was computed
     */
    public boolean frame(long captureNs, long nowNs, List<Tag> tags) {

        expire(nowNs);

        // DEBUG: show bad timestamps
        state.loopNs = nowNs;

        // Reject obviously invalid timestamps
        if (captureNs <= 0) {
            loseTarget();
            return false;
        }

        // First frame
        if (lastFrameNs == 0) {
            lastFrameNs = captureNs;
        }

        double dt = Math.max(
                LOOP_S,
                (captureNs - lastFrameNs) * SECONDS_PER_NS
        );

        lastFrameNs = captureNs;

        Tag tag = select(tags, TARGET_IDS);

        if (tag == null) {
            loseTarget();
            return false;
        }

        track(tag, dt);
        return true;
    }

    private void track(Tag tag, double dt) {
        boolean restart = targetId != tag.id || dt > MAX_FRAME_AGE_S;
        state.rawBearingDeg = bearingDeg(tag);
        updateFilter(state.rawBearingDeg, state.filteredBearingDeg, dt, restart);
        double error = CAMERA_SIGN * (state.filteredBearingDeg - AIM_BEARING_DEG);
        updateCommand(error, restart ? LOOP_S : dt);
        targetId = tag.id;
        state.tagId = tag.id;
        state.tracking = true;
    }

    private void updateFilter(double raw, double previous, double dt, boolean restart) {
        cameraStageOne = restart ? raw : lowPass(cameraStageOne, raw, dt, CAMERA_POLE_1_HZ);
        state.filteredBearingDeg = restart ? raw : lowPass(previous, cameraStageOne, dt, CAMERA_POLE_2_HZ);
        if (restart) integral = command;
        double slope = restart ? 0 : CAMERA_SIGN * (state.filteredBearingDeg - previous) / dt;
        rate = restart ? 0 : lowPass(rate, slope, dt, DERIVATIVE_HZ);
    }

    /**
     * PIDf with a filtered derivative. Input is signed bearing error in degrees.
     * Output is absolute turret demand in degrees. The integral uses conditional anti-windup.
     */
    private void updateCommand(double error, double dt) {
        double correction = KP * error + KD * rate;
        double candidate = integral + KI * error * dt;
        double low = limit(false), high = limit(true);
        double trial = candidate + correction;
        if (trial == clamp(trial, low, high) || (trial > high && error < 0)
                || (trial < low && error > 0)) integral = candidate;
        command = clamp(integral + correction, low, high);
    }

    private static double limit(boolean upper) {
        double left = servoLimit(LEFT_ZERO, LEFT_SIGN, upper);
        double right = servoLimit(RIGHT_ZERO, RIGHT_SIGN, upper);
        return upper ? Math.min(NOMINAL_MAX_DEG, Math.min(left, right))
                : Math.max(NOMINAL_MIN_DEG, Math.max(left, right));
    }

    private static double servoLimit(double zero, double sign, boolean upper) {
        double pwm = upper == (sign > 0) ? PWM_MAX : PWM_MIN;
        return (pwm - zero) * SHAFT_DEG_PER_PWM / (sign * GEAR_RATIO);
    }

    private void estimate(double measured) {
        gearAngle = clamp(gearAngle, command - BACKLASH_HALF_DEG, command + BACKLASH_HALF_DEG);
        double blend = -Math.expm1(-Math.max(0, state.loopSeconds) / SERVO_TAU_S);
        state.turretDeg = Double.isFinite(measured) ? measured
                : state.turretDeg + blend * (gearAngle - state.turretDeg);
    }

    private boolean loseTarget() {
        targetId = -1;
        state.tagId = -1;
        state.tracking = false;
        state.rawBearingDeg = Double.NaN;
        state.filteredBearingDeg = Double.NaN;
        return false;
    }

    private static double lowPass(double previous, double input, double dt, double hz) {
        return previous - Math.expm1(-2 * Math.PI * hz * dt) * (input - previous);
    }

    private static double ageSeconds(long nowNs, long captureNs) {
        return (nowNs - captureNs) * SECONDS_PER_NS;
    }

    private static double clamp(double value, double low, double high) {
        return Math.max(low, Math.min(high, value));
    }
}