package org.firstinspires.ftc.teamcode.shooter;

import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Knows how far a shot is: how many balls were fired, and whether one is left that the sensors do not see. The last ball can stay in
 * the dead zone between the last sensor and the wheel, as no other ball pushes it. It is there if the wheel has not lost speed since
 * the sensors became empty: in 386 of 429 recorded volleys it did so at once.
 */
class BallTracker {
    private static final double EMPTY_SECONDS = 0.1; // Longer than the sensors miss a ball that rolls from one slot to the next
    private static final double SAME_BALL_SECONDS = 0.12; // The wheel can lose speed this long before the sensors become empty
    private static final int MAX_BACK_UPS = 2; // Per shot

    private final BallCounter counter = new BallCounter();
    private int expectedBalls = 0; // 0 if not known
    private int extraPulses = 0; // In this shot

    // By the sensors
    private final ElapsedTime emptyTimer = new ElapsedTime(); // Time since they saw a ball
    private boolean ballsSeen = true; // Without flickers
    private boolean seenNow = true; // The latest reading
    private final ElapsedTime dropTimer = new ElapsedTime(); // Time since the wheel last lost speed to a ball
    private boolean deadZoneEmpty = false; // Backing up showed that no ball is there
    private int firedBeforeEmpty = 0; // Balls that were fired while they still saw some
    private int lastPulses = 0; // Long pulses for the last ball since then
    private int backUps = 0; // In this shot

    /** Call when a shot starts to spin up. */
    void startShot() {
        expectedBalls = 0;
        extraPulses = 0;
        firedBeforeEmpty = 0;
        lastPulses = 0;
        backUps = 0;
        deadZoneEmpty = false;
    }

    /** Call when the feeder starts. */
    void startFeeding() {
        counter.reset();
        firedBeforeEmpty = 0;
    }

    /** Call once per loop while feeding, with the latest reading and not an average. */
    void update(double velocity, double targetVelocity) {
        int before = counter.getCount();
        counter.update(velocity, targetVelocity);
        if (counter.getCount() > before) dropTimer.reset();
        if (ballsSeen) firedBeforeEmpty = counter.getCount(); // While a sensor still sees the last ball, a drop is from the one ahead
    }

    void expectBalls(int balls) {
        expectedBalls = balls;
    }

    void setBallsSeen(boolean seen) {
        boolean flicker = seen && !seenNow && isLastBall(); // Once empty, a single reading does not count
        seenNow = seen;
        if (flicker) return;
        ballsSeen = seen;
        if (!seen) return;
        deadZoneEmpty = false;
        emptyTimer.reset();
        firedBeforeEmpty = counter.getCount();
        lastPulses = 0;
    }

    /** Call for every long pulse. */
    void countLastPulse() {
        lastPulses++;
    }

    void countBackUp() {
        backUps++;
    }

    /** Call if no sensor saw a ball after backing up. */
    void setDeadZoneEmpty() {
        deadZoneEmpty = true;
    }

    void countExtraPulse() {
        extraPulses++;
    }

    /** Whether the sensors see no more balls. At most one is left then, so a long pulse can't release two. */
    boolean isLastBall() {
        return !ballsSeen && emptyTimer.seconds() > EMPTY_SECONDS;
    }

    /** Whether the last ball has passed the sensors, but the wheel has not lost speed to it, or to fewer balls than were loaded. */
    boolean isInDeadZone() {
        return isLastBall() && isLastBallMissing();
    }

    private boolean isLastBallMissing() {
        if (deadZoneEmpty) return false;
        if (counter.getCount() < expectedBalls) return true;
        boolean droppedSince = counter.getCount() > firedBeforeEmpty;
        boolean droppedJustBefore = counter.getCount() > 0 && dropTimer.seconds() - emptyTimer.seconds() < SAME_BALL_SECONDS;
        return !droppedSince && !droppedJustBefore;
    }

    /** Whether the feeder should back up: a long pulse did not get the last ball out of the dead zone. Only for after that pulse. */
    boolean isLastBallStuck() {
        return isInDeadZone() && lastPulses > 0 && backUps < MAX_BACK_UPS;
    }

    /** Whether a sensor sees a ball right now, even if it is a flicker. */
    boolean isBallSeenNow() {
        return seenNow;
    }

    /** Whether a ball seems to be left that the sensors do not see, and there can still be an extra pulse. */
    boolean isMissingBalls() {
        if (extraPulses >= ShooterConfig.MAX_EXTRA_PULSES) return false;
        if (ballsSeen) return counter.getCount() < expectedBalls;
        return isLastBallMissing() && lastPulses < 2;
    }

    int getFiredBalls() {
        return counter.getCount();
    }

    int getBackUps() {
        return backUps;
    }

    int getExtraPulses() {
        return extraPulses;
    }
}
