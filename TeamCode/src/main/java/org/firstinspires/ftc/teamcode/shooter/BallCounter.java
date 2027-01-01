package org.firstinspires.ftc.teamcode.shooter;

/**
 * Counts the balls that were really fired: each one takes speed from the wheel. The ball sensors can't tell, as a ball that is
 * stuck in the feeder has already passed them.
 */
class BallCounter {
    // Ticks per second. One ball takes 80 to 180, two that leave together take over 200
    private static final double ONE_BALL = 65, TWO_BALLS = 190;
    private static final double REGAINED = 60; // Above the lowest speed: the wheel speeds up again, so the next drop is a new ball
    private static final double NEAR_TARGET = 25;

    private double last = 0, secondLast = 0; // Readings of this shot, 0 before there are any
    private double high = 0, low = 0; // Of the present drop
    private boolean dropping = false;
    private boolean countedTwo = false; // In the present drop
    private int count = 0;

    /** Call at the start of a shot. */
    void reset() {
        count = 0;
        last = 0;
        secondLast = 0;
        dropping = false;
    }

    /**
     * Call once per loop.
     * @param velocity The latest reading, not averaged, as that would hide the drops
     */
    void update(double velocity, double targetVelocity) {
        if (dropping) {
            low = Math.min(low, velocity);
            if (velocity - low >= REGAINED || velocity >= targetVelocity - NEAR_TARGET) dropping = false;
        } else {
            high = Math.max(last, secondLast);
            if (high - velocity >= ONE_BALL) {
                dropping = true;
                countedTwo = false;
                low = velocity;
                count++;
            }
        }
        if (dropping && !countedTwo && high - low >= TWO_BALLS) {
            countedTwo = true;
            count++;
        }
        secondLast = last;
        last = velocity;
    }

    /** Balls fired since reset(). */
    int getCount() {
        return count;
    }
}
