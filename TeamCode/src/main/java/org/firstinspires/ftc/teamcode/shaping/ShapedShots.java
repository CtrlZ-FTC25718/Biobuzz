package org.firstinspires.ftc.teamcode.shaping;

import java.io.IOException;

/**
 * The shaped references chosen for matches, one for each number of balls. Create it in init(), as
 * it reads files.
 */
public class ShapedShots {
    private final ShooterRun[] shots = new ShooterRun[ShapingFiles.MAX_BALLS + 1];

    public ShapedShots() {
        for (int balls = 1; balls <= ShapingFiles.MAX_BALLS; balls++) {
            try {
                shots[balls] = ShooterRun.load(ShapingFiles.match(balls));
            } catch (IOException e) {
                shots[balls] = null; // Not saved yet
            }
        }
    }

    /** Returns the reference for this many balls, or null if none was saved for it. */
    public ShooterRun forBalls(int balls) {
        return balls >= 1 && balls < shots.length ? shots[balls] : null;
    }

    /** Lists the ball counts that have a reference, for telemetry. */
    public String available() {
        StringBuilder text = new StringBuilder();
        for (int balls = 1; balls < shots.length; balls++) {
            if (shots[balls] != null) text.append(balls).append(" ");
        }
        return text.length() == 0 ? "none" : text.toString().trim();
    }
}
