package org.firstinspires.ftc.teamcode.test;

/** A power that switches between plus and minus at irregular times, for {@link TurretSysID}. The same sequence every time. */
public class TurretExcitation {
    private static final int SEED = 0xA5, FIRST_INTERVAL = 8;

    private final double amplitude;
    private final int minInterval, maxInterval; // Samples between switches

    private int random = SEED; // An 8 bit shift register, never 0
    private int samples = 0; // Since the last switch
    private int interval = FIRST_INTERVAL;
    private double command;

    /**
     * @param amplitude Power, 0 to 1
     * @param minInterval Fewest samples between two switches
     * @param maxInterval Most samples between two switches
     */
    public TurretExcitation(double amplitude, int minInterval, int maxInterval) {
        this.amplitude = amplitude;
        this.minInterval = minInterval;
        this.maxInterval = maxInterval;
        command = amplitude;
    }

    /** Starts the same sequence again. */
    public void reset() {
        random = SEED;
        samples = 0;
        interval = FIRST_INTERVAL;
        command = amplitude;
    }

    /** The power for the next sample. */
    public double next() {
        samples++;
        if (samples >= interval) {
            samples = 0;
            shiftRandom();
            interval = minInterval + random % (maxInterval - minInterval + 1);
            command = (random & 1) == 1 ? amplitude : -amplitude;
        }
        return command;
    }

    private void shiftRandom() {
        int newBit = ((random >> 7) ^ (random >> 5) ^ (random >> 4) ^ (random >> 3)) & 1;
        random = ((random << 1) | newBit) & 0xFF;
        if (random == 0) random = SEED;
    }
}
