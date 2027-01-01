package org.firstinspires.ftc.teamcode.shooter;

import com.acmerobotics.dashboard.config.Config;

/**
 * All settings of the flywheel and the feeder. This is the only place to change them: Shooter, Robot and the test OpModes
 * read them from here. The wheel holds a constant velocity, and the feeder is pulsed so that the wheel recovers between
 * balls. Editable live in FTC Dashboard, but only until the app restarts, so copy good values back here. Velocities are in
 * encoder ticks per second, times in seconds.
 */
@Config
public class ShooterConfig {
    private static final double GRAVITY = 386.1; // in/s^2

    /**
     * Tuned on the robot at TUNED_DISTANCE from the target, which is the start of BlueNorthAuto. getVelocity() calculates
     * all other distances from it, so this is the one to tune. Balls land low everywhere: raise it, by 12 to 15 per inch.
     * Check it again after changing PULSE_GAP_SECONDS: a longer gap lets the wheel recover more, so balls leave faster.
     */
    public static double TARGET_VELOCITY = 1440;
    /** Inches from the target at which TARGET_VELOCITY was tuned. */
    public static double TUNED_DISTANCE = 45.7;
    /**
     * Degrees above the floor at which a ball leaves: 90 minus the 22 of the ramp. If the velocity is right at
     * TUNED_DISTANCE, but close shots go too far and far ones fall short, the real angle is steeper: raise it.
     */
    public static double LAUNCH_ANGLE = 68;
    /**
     * Velocity added for the angle between the wheel, which turns with the turret, and the intake, which does not: nothing
     * straight back (turret at 180), this much at 90 degrees, and twice as much at 0. If only shots with a turned turret land low,
     * raise it; if they go too far, lower it. Shots at 80 degrees from 37 in tipped the hive at 1393 to 1450, and flew too far at
     * 1480. With 40 they are at 1446, so raise it in small steps.
     */
    public static double TURRET_VELOCITY = 40;
    // LAUNCH_HEIGHT is an estimate, not measured
    /** Inches above the floor at which a ball leaves. */
    public static double LAUNCH_HEIGHT = 14;
    /** Inches above the floor of the middle of the opening of a raised cell. */
    public static double TARGET_HEIGHT = 59.6;
    /** Closer shots use the velocity for this distance. The ball would fly up along the opening there, and not into it. */
    public static double MIN_SHOT_DISTANCE = 30;
    /** Farther shots than this allows fall short. The wheel must be able to reach it on a low battery, or it never feeds. */
    public static double MAX_VELOCITY = 1800;
    /** Balls are only shot while collecting if the robot is slower than this, in in/s, as its speed carries over to them. */
    public static double MAX_COLLECT_SHOT_SPEED = 3;
    /** Added to the target while the driver holds the boost button in TeleOp. */
    public static double BOOST_VELOCITY = 100;

    /** Gains of the velocity control in the hub. The velocities were tuned with these. Read when the OpMode is initialized. */
    public static double KP = 86;
    /** The other gain: power for the wanted velocity itself, not for the error. Read when the OpMode is initialized. */
    public static double KF = 17;
    /** The most that a low battery may raise the gains by. */
    public static double MAX_GAIN_SCALE = 1.2;

    /** How many of the latest readings the measured velocity is averaged over. Read when the OpMode is initialized. */
    public static int VELOCITY_READINGS = 5;
    /** The averaged velocity is steady while it stays within this band, in ticks per second. */
    public static double STEADY_BAND = 20;
    /** How long the velocity must stay within STEADY_BAND. */
    public static double STEADY_SECONDS = 0.4;
    /** A steady wheel this close to its target is ready. It idles about 21 above the target. */
    public static double READY_TOLERANCE = 35;
    /** Wait between the wheel being ready and the feeder starting. */
    public static double PRE_FEED_SECONDS = 0.5;
    /** From the start of a shot until an auto feeds even if the wheel is not ready. */
    public static double AUTO_TIMEOUT = 2.0;

    /** Feeder power while firing. Below 0.75 it does not feed. */
    public static double FEEDER_POWER = 1;
    /** False feeds without gaps. */
    public static boolean PULSE_FEEDER = true;
    /** Length of the first pulse of a shot. */
    public static double FIRST_PULSE_SECONDS = 0.05;
    /** Two balls per pulse: shorten. No ball in some pulses: lengthen. */
    public static double PULSE_SECONDS = 0.065;
    /**
     * Length of a pulse once the sensors see no more balls, and after backing up. There is no other ball that could come out with the
     * last one.
     */
    public static double LAST_PULSE_SECONDS = 0.3;
    /**
     * If the wheel loses no speed to the last ball after a long pulse, the ball is stuck before it. So the feeder runs backward until a
     * sensor sees the ball, and then pushes it with another long pulse. If none sees it for this long, no ball is there, and the shot
     * ends. In the logs, hidden balls appeared within 0.14 s. 0 turns this off.
     */
    public static double BACK_UP_SECONDS = 0.2;
    /** Shortest time between pulses. The wheel regains what one ball takes in about 0.21 s. */
    public static double PULSE_GAP_SECONDS = 0.32;
    /** Feeder power between pulses. 0 brakes; slightly negative holds the next ball back. */
    public static double PULSE_GAP_POWER = 0;
    /** From the feeder starting to the end of a shot in Robot. The last SHOT_END_SECONDS have no pulses. */
    public static double FEED_SECONDS = 2.0;
    /** No pulse starts in this last part of a shot, so that the last ball still gets out. */
    public static double SHOT_END_SECONDS = 0.25;
    /** If fewer balls were fired than loaded, or the last one seems stuck, a shot goes on for up to this many pulses more. 0: off. */
    public static int MAX_EXTRA_PULSES = 3;

    /**
     * After every volley of an auto, both intakes and the feeder run backward for this long, or until a sensor sees a ball. So a ball
     * that is left before the wheel is counted and shot with the next volley. 0 turns this off.
     */
    public static double CLEAR_SECONDS = 0.5;

    /** Moves balls into place without firing them. */
    public static double LOAD_FEEDER_POWER = 0.4;
    /** Balls count as loaded once the sensors have not changed for this long. */
    public static double LOAD_SETTLE_SECONDS = 0.5;

    /**
     * The wheel velocity for a shot.
     * @param distance Inches along the floor, from the odometry center to the target of the turret
     * @param turretAngle Of the turret in radians, where pi is the back of the robot
     */
    public static double getVelocity(double distance, double turretAngle) {
        double velocity = TARGET_VELOCITY * getBallSpeed(Math.max(distance, MIN_SHOT_DISTANCE)) / getBallSpeed(TUNED_DISTANCE);
        if (!(velocity > 0)) return TARGET_VELOCITY; // A setting makes the shot impossible
        velocity += TURRET_VELOCITY * (1 + Math.cos(turretAngle)); // 0 at the back, where the cosine is -1
        return Math.min(velocity, MAX_VELOCITY);
    }

    /**
     * The speed in in/s that takes a ball to the middle of the opening, from projectile motion without air drag:
     * rise = distance * tan(angle) - gravity * distance^2 / (2 * speed^2 * cos(angle)^2), solved for the speed.
     * With a fixed ramp, the distance alone decides the angle at which the ball arrives. It is normal to the opening, and
     * the opening widest for it, at 2 * rise / (tan(LAUNCH_ANGLE) - tan(29)), now 47.5 in.
     */
    private static double getBallSpeed(double distance) {
        double angle = Math.toRadians(LAUNCH_ANGLE);
        double drop = distance * Math.tan(angle) - (TARGET_HEIGHT - LAUNCH_HEIGHT); // Below a straight line, due to gravity
        return distance / Math.cos(angle) * Math.sqrt(GRAVITY / (2 * drop));
    }
}
