package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

/**
 * How Shooter fires: a constant wheel velocity, with the feeder pulsed so that the wheel recovers
 * between balls. Editable live in FTC Dashboard. Dashboard edits are lost when the app restarts, so
 * copy good values back here. Velocities are in encoder ticks/s, times in seconds.
 */
@Config
public class ShooterConfig {
    /** Read when the OpMode is initialized. */
    public static double TARGET_VELOCITY = 1450;
    /**
     * Wheel velocities by distance, for OpModes that call Robot.setVelocityByDistance(true): one tile closer to the
     * north hive than the start, in front of the south flower, and in the south flower. TARGET_VELOCITY is for the
     * start and farther away. Calculated from TARGET_VELOCITY, so tune each on the robot. Too far: lower it.
     */
    public static double NEAR_VELOCITY = 1290; //1340 w/ bat buffer, not tested
    public static double SOUTH_VELOCITY = 1400;
    public static double FLOWER_VELOCITY = 1415; //1450 w/bat buffer, not tested
    /** Balls are only shot while collecting if the robot is slower than this, in in/s, as its speed carries over to them. */
    public static double MAX_COLLECT_SHOT_SPEED = 3;
    /** Added to the target while the driver holds the boost button in TeleOp. */
    public static double BOOST_VELOCITY = 100;
    /**
     * The wheel counts as ready when it is steady and this close to the target. Compared with an
     * average of 5 readings, so this is for the wheel idling about 21 above the target, not for noise.
     */
    public static double READY_TOLERANCE = 35;
    /** Wait between the wheel being ready and the feeder starting. */
    public static double PRE_FEED_SECONDS = 0.5;

    /** Feeder power while firing. Below 0.75 it does not feed. */
    public static double FEEDER_POWER = 1;
    /** False feeds without gaps. */
    public static boolean PULSE_FEEDER = true;
    public static double FIRST_PULSE_SECONDS = 0.05;
    /** Two balls per pulse: shorten. No ball in some pulses: lengthen. */
    public static double PULSE_SECONDS = 0.07;
    /** Shortest time between pulses. The wheel regains what one ball takes in about 0.21 s. */
    public static double PULSE_GAP_SECONDS = 0.25;
    /** Feeder power between pulses. 0 brakes; slightly negative holds the next ball back. */
    public static double PULSE_GAP_POWER = 0;
    /** From the feeder starting to the end of a shot in Robot. The last 0.25 s has no pulses. */
    public static double FEED_SECONDS = 2.0;

    /** Moves balls into place without firing them. */
    public static double LOAD_FEEDER_POWER = 0.4;
    /** Balls count as loaded once the sensors have not changed for this long. */
    public static double LOAD_SETTLE_SECONDS = 0.5;

    /** The velocity for a distance in inches from the odometry center to the middle of the opening of the hive. */
    static double getVelocity(double distance) {
        double[] distances = {27.6, 38.7, 47.3, 51.5};
        double[] velocities = {NEAR_VELOCITY, SOUTH_VELOCITY, FLOWER_VELOCITY, TARGET_VELOCITY};
        if (distance <= distances[0]) return velocities[0];
        for (int i = 1; i < distances.length; i++) {
            if (distance < distances[i]) {
                double part = (distance - distances[i - 1]) / (distances[i] - distances[i - 1]);
                return velocities[i - 1] + part * (velocities[i] - velocities[i - 1]);
            }
        }
        return velocities[velocities.length - 1];
    }
}
