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

    // Steps 2 and 3: firing runs. Step 3 reuses the target, gains and feeder power
    // saved with the baseline, so changing them means recording a new baseline.
    public static double TARGET_VELOCITY = 1500;
    public static double P = Shooter.KP;
    public static double F = Shooter.KF;
    public static double FEEDER_POWER = 1.0;
    public static double LOAD_FEEDER_POWER = 0.2;
    /** Loading stops once the sensors have seen all balls for this long. */
    public static double LOAD_SETTLE_SECONDS = 0.5;
    /** Time recorded before the feeder starts. The shaped reference uses it to act early. */
    public static double PRE_FEED_SECONDS = 0.5;
    public static double FEED_SECONDS = 3.5;
    /** Baseline runs to average. More runs cancel more encoder noise. */
    public static int BASELINE_RUNS = 3;
    /** The wheel counts as ready when it is steady and this close to the target. */
    public static double READY_TOLERANCE = 100;

    // Step 3: shaping
    /** Share of each new attempt in what the shaper learns from. Higher adapts faster but follows noise. */
    public static double LEARNING_RATE = 0.3;
    /** 0 reduces the average error, 1 only the largest errors. */
    public static double PEAK_WEIGHT = 0.8;
    /** How many times worse too slow is than too fast. Higher means a bigger boost and smaller dip. */
    public static double SLOW_WEIGHT = 2;
}
