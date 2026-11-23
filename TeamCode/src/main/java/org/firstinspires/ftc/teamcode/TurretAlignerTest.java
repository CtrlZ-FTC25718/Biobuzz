package org.firstinspires.ftc.teamcode;

import java.util.Arrays;
import java.util.Collections;
import static org.firstinspires.ftc.teamcode.TurretConstants.*;

/**
 * Standalone pipeline tests. No FTC SDK or JUnit required.
 * @author Ariel Fu * @version 2.0
 */
public final class TurretAlignerTest {
    private static final long STEP_NS = Math.round(LOOP_S / SECONDS_PER_NS);
    private static final double EPS = 1e-9;
    private static final double STEP_TEST_DURATION_S = 8.0; // MATLAB v2.0 nominal run.
    private static int failures;

    private interface Test { void run() throws Exception; }

    public static void main(String[] args) {
        test("ID priority across a frame", TurretAlignerTest::priority);
        test("horizontal bearing and PWM direction", TurretAlignerTest::axis);
        test("wrong ID holds position", TurretAlignerTest::wrongId);
        test("invalid translation is skipped", TurretAlignerTest::invalid);
        test("two camera stages use measured frame spacing", TurretAlignerTest::filter);
        test("duplicate frame is ignored", TurretAlignerTest::duplicate);
        test("empty frame holds position", TurretAlignerTest::empty);
        remaining();
    }

    private static void remaining() {
        test("stale stream holds position", TurretAlignerTest::timeout);
        test("delayed frame is rejected", TurretAlignerTest::delayed);
        test("reacquisition clears old bearing", TurretAlignerTest::reacquire);
        test("saturation and reversal", TurretAlignerTest::saturation);
        test("odometry, voltage and feedback telemetry", TurretAlignerTest::measurements);
        test("closed-loop settling and overshoot", TurretAlignerTest::response);
        if (failures != 0) throw new AssertionError(failures + " test failures");
    }

    private static void test(String name, Test scenario) {
        try {
            scenario.run();
            System.out.println("PASS " + name);
        } catch (Exception | AssertionError failure) {
            failures++;
            System.err.println("FAIL " + name + " " + failure);
        }
    }

    private static void priority() {
        TurretAligner a = new TurretAligner();
        a.frame(STEP_NS, STEP_NS, Arrays.asList(tag(TARGET_IDS[1], -10), tag(TARGET_IDS[0], 10)));
        check(a.state().tagId == TARGET_IDS[0] && a.commandDeg() > 0);
    }

    private static void axis() {
        TurretAligner a = new TurretAligner();
        feed(a, 1, -30);
        near(a.state().rawBearingDeg, -30);
        check(a.commandDeg() < 0);
        near(a.servoPosition(true), LEFT_ZERO + LEFT_SIGN * a.shaftTargetDeg() / SHAFT_DEG_PER_PWM);
        near(a.servoPosition(false), RIGHT_ZERO + RIGHT_SIGN * a.shaftTargetDeg() / SHAFT_DEG_PER_PWM);
    }

    private static void wrongId() {
        TurretAligner a = new TurretAligner();
        check(!a.frame(STEP_NS, STEP_NS, Collections.singletonList(tag(-1, 12))));
        near(a.commandDeg(), 0);
    }

    private static void invalid() {
        TurretAligner a = new TurretAligner();
        a.frame(STEP_NS, STEP_NS, Arrays.asList(new TurretAligner.Tag(TARGET_IDS[0], Double.NaN, 1),
                new TurretAligner.Tag(TARGET_IDS[0], 0, -1), tag(TARGET_IDS[1], 5)));
        check(a.state().tagId == TARGET_IDS[1]);
    }

    private static void filter() {
        TurretAligner a = new TurretAligner();
        feed(a, 1, 8);
        near(a.state().filteredBearingDeg, 8);
        feed(a, 3, 28);
        double first = filterToward(8, 28, CAMERA_POLE_1_HZ, 2 * LOOP_S);
        double second = filterToward(8, first, CAMERA_POLE_2_HZ, 2 * LOOP_S);
        near(a.state().filteredBearingDeg, second);
        verifyFilterMemory(a, first, second);
    }

    private static void verifyFilterMemory(TurretAligner a, double first, double second) {
        feed(a, 4, 8);
        double nextFirst = filterToward(first, 8, CAMERA_POLE_1_HZ, LOOP_S);
        near(a.state().filteredBearingDeg, filterToward(second, nextFirst, CAMERA_POLE_2_HZ, LOOP_S));
    }

    private static double filterToward(double previous, double input, double hz, double dt) {
        return previous + (1 - Math.exp(-2 * Math.PI * hz * dt)) * (input - previous);
    }

    private static void duplicate() {
        TurretAligner a = new TurretAligner();
        feed(a, 1, 20);
        double held = a.commandDeg();
        check(!feed(a, 1, -20));
        near(a.commandDeg(), held);
    }

    private static void empty() {
        TurretAligner a = new TurretAligner();
        feed(a, 1, 20);
        double held = a.commandDeg();
        check(!a.frame(2 * STEP_NS, 2 * STEP_NS, Collections.emptyList()));
        check(!a.state().tracking);
        near(a.commandDeg(), held);
    }

    private static void timeout() {
        TurretAligner a = new TurretAligner();
        feed(a, 1, 20);
        double held = a.commandDeg();
        a.expire(20 * STEP_NS);
        check(!a.state().tracking && Double.isNaN(a.state().filteredBearingDeg));
        near(a.commandDeg(), held);
    }

    private static void delayed() {
        TurretAligner a = new TurretAligner();
        check(!a.frame(STEP_NS, 20 * STEP_NS, Collections.singletonList(tag(TARGET_IDS[0], 10))));
        near(a.commandDeg(), 0);
    }

    private static void reacquire() {
        TurretAligner a = new TurretAligner();
        feed(a, 1, 20);
        a.expire(20 * STEP_NS);
        feed(a, 21, -15);
        near(a.state().filteredBearingDeg, -15);
        check(a.state().tracking);
        feed(a, 22, -15);
        near(a.state().filteredBearingDeg, -15);
    }

    private static void saturation() {
        TurretAligner a = new TurretAligner();
        for (int k = 1; k <= 100; k++) feed(a, k, 85);
        near(a.servoPosition(true), LEFT_SIGN > 0 ? PWM_MAX : PWM_MIN);
        feed(a, 101, -85);
        check(a.commandDeg() < NOMINAL_MAX_DEG);
    }

    private static void measurements() {
        TurretAligner a = new TurretAligner();
        a.measure(STEP_NS, 13, 1, 2, 0.3, 4);
        a.measure(2 * STEP_NS, 12, 5, 6, 0.7, 8);
        TurretAligner.State s = a.state();
        check(s.loopNs == 2 * STEP_NS && s.batteryVolts == 12 && s.x == 5 && s.y == 6);
        near(s.loopSeconds, LOOP_S);
        near(s.headingRad, 0.7);
        near(s.turretDeg, 8);
    }

    private static void response() {
        TurretAligner a = new TurretAligner();
        double target = 15, peak = 0, lastOutside = 0;
        for (int k = 1; k <= Math.round(STEP_TEST_DURATION_S / LOOP_S) + 1; k++) {
            double actual = plantStep(a, k, target);
            peak = Math.max(actual, peak);
            if (Math.abs(target - actual) > 0.02 * target) lastOutside = (k - 1) * LOOP_S;
        }
        check(lastOutside + LOOP_S < 1 && peak < 1.10 * target);
    }

    private static double plantStep(TurretAligner a, int k, double target) {
        a.measure(k * STEP_NS, 12, 0, 0, 0, Double.NaN);
        double actual = a.state().turretDeg;
        feed(a, k, target - actual);
        return actual;
    }

    private static boolean feed(TurretAligner a, int step, double degrees) {
        return a.frame(step * STEP_NS, step * STEP_NS, Collections.singletonList(tag(TARGET_IDS[0], degrees)));
    }

    private static TurretAligner.Tag tag(int id, double degrees) {
        return new TurretAligner.Tag(id, Math.tan(Math.toRadians(degrees)), 1);
    }

    private static void near(double actual, double expected) { check(Math.abs(actual - expected) < EPS); }

    private static void check(boolean condition) {
        if (!condition) throw new AssertionError("Unexpected pipeline result");
    }
}