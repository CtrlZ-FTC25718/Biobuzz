
package org.firstinspires.ftc.teamcode;

public class TurretExcitation {

    private final double amplitude;
    private final int minInterval;
    private final int maxInterval;

    private int lfsr = 0xA5;
    private int counter = 0;
    private int interval = 8;

    private double command;

    public TurretExcitation(double amplitude,
                            int minInterval,
                            int maxInterval) {

        this.amplitude = amplitude;
        this.minInterval = minInterval;
        this.maxInterval = maxInterval;

        command = amplitude;
    }

    public double next() {

        if (++counter >= interval) {

            counter = 0;

            int feedback =
                    ((lfsr >> 7) ^
                            (lfsr >> 5) ^
                            (lfsr >> 4) ^
                            (lfsr >> 3)) & 1;

            lfsr = ((lfsr << 1) | feedback) & 0xFF;

            if (lfsr == 0) lfsr = 0xA5;

            interval = minInterval +
                    (lfsr % (maxInterval - minInterval + 1));

            command = (lfsr & 1) == 1
                    ? amplitude
                    : -amplitude;
        }

        return command;
    }

    public void reset() {

        lfsr = 0xA5;
        counter = 0;
        interval = 8;
        command = amplitude;
    }
}
