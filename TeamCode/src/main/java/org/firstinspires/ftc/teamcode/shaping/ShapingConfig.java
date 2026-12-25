package org.firstinspires.ftc.teamcode.shaping;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.Shooter;

/**
 * Settings for the shooter shaping OpModes, editable live in FTC Dashboard.
 * Dashboard edits are lost when the app restarts, so copy good values back here.
 * Velocities are in encoder ticks/s, times in seconds.
 */
@Config
public class ShapingConfig {
    // Step 1: system ID
    public static double STEP_POWER = 1.0;
    public static double STEP_SECONDS = 6.0;

    // Steps 2 and 3: four ball runs. Step 3 reuses the target, gains and feeder power
    // saved with the baseline, so changing them means recording a new baseline.
    public static double TARGET_VELOCITY = 1500;
    public static double P = Shooter.KP;
    public static double F = Shooter.KF;
    public static double FEEDER_POWER = 1.0;
    public static double LOAD_FEEDER_POWER = 0.2;
    /** Time recorded before the feeder starts. The shaped reference uses it to act early. */
    public static double PRE_FEED_SECONDS = 0.5;
    public static double FEED_SECONDS = 3.5;
    /** The wheel counts as ready when it is steady and this close to the target. */
    public static double READY_TOLERANCE = 100;

    // Step 3: shaping
    /** Largest speed difference between shots to accept before holding a lower speed. */
    public static double MAX_SPREAD = 40;
    /** Lowest speed to hold, as a fraction of the target. 1 always aims for the full target. */
    public static double MIN_SPEED_FRACTION = 0.8;

    // Analysis
    /** Mean velocity must fall by at least this much to count as a shot. */
    public static double SHOT_DROP = 50;
}
