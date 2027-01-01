package org.firstinspires.ftc.teamcode.shooter;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Turns the turret from side to side to look for tags: first 60 degrees to both sides of where it was, then all the way to both
 * ends. It always stays clear of the clip angle. Robot stops it as soon as the camera sees a tag.
 */
public class TagSweep {
    // Degrees from the front, counterclockwise and not wrapped, like the angle of the turret. The clip angle is at 90 and -270
    private static final double MIN_ANGLE = -262, MAX_ANGLE = 82;
    private static final double SIDE_ANGLE = 60;
    private static final double SPEED = 120; // Per second. A tag stays in view for about 0.4 s, which is several pictures
    private static final double LEAD = 30; // The most that the reference is ahead of the turret, which limits the power
    private static final double ARRIVED = 8;
    private static final double MAX_SECONDS = 12; // In case the turret is stuck

    private final Shooter shooter;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime timer = new ElapsedTime(); // Time since the start
    private double[] stops = {};
    private int next = 0;
    private double reference;

    /** Does not move anything until start(). */
    public TagSweep(Shooter shooter) {
        this.shooter = shooter;
    }

    /** Starts from where the turret points now. */
    public void start() {
        reference = Math.toDegrees(shooter.getState());
        stops = new double[]{limit(reference + SIDE_ANGLE), limit(reference - SIDE_ANGLE), MAX_ANGLE, MIN_ANGLE};
        next = 0;
        loopTimer.reset();
        timer.reset();
    }

    private static double limit(double angle) {
        return Range.clip(angle, MIN_ANGLE, MAX_ANGLE);
    }

    /** Call once per loop instead of track(). Moves the turret, and ends by itself after the last stop. */
    public void update() {
        shooter.updateState();
        double angle = Math.toDegrees(shooter.getState());
        if (Math.abs(stops[next] - angle) < ARRIVED) next++;
        if (next == stops.length || timer.seconds() > MAX_SECONDS) {
            stop();
            return;
        }
        double change = SPEED * Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();
        reference = Range.clip(stops[next], reference - change, reference + change);
        reference = Range.clip(reference, angle - LEAD, angle + LEAD);
        shooter.turnTo(Math.toRadians(reference));
    }

    /** Ends it. track() then turns the turret back. */
    public void stop() {
        stops = new double[]{};
        next = 0;
    }

    /** Whether it still looks for tags. */
    public boolean isRunning() {
        return stops.length > 0;
    }
}
