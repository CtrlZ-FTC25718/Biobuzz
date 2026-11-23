package org.firstinspires.ftc.teamcode;

/**
 * Calibration and controller settings for an Axon turret.
 * @author Ariel Fu
 * @version 2.1
 */
public final class TurretConstants {
    public static final String LEFT_SERVO = "turretServoLeft";
    public static final String RIGHT_SERVO = "turretServoRight";
    public static final String LIMELIGHT = "limelight";
    public static final int LIMELIGHT_PIPELINE = 0;
    public static final double MANUAL_PWM_STEP = 0.005;
    public static final int[] TARGET_IDS = {43, 44, 45, 42}; // Priority order. Set for your field.
    public static final double LOOP_S = 0.020, MAX_FRAME_AGE_S = 0.15;
    // MATLAB v2.0 joint search, synthetic plant fit. Fixed during operation.
    public static final double CAMERA_POLE_1_HZ = 0.50973, CAMERA_POLE_2_HZ = 1.52920;
    public static final double DERIVATIVE_HZ = 5.0;
    public static final double CAMERA_SIGN = 1, AIM_BEARING_DEG = 0;
    public static final double KP = 0.70, KI = 2.0, KD = 0.01;
    public static final double LEFT_ZERO = 0.50, RIGHT_ZERO = 0.50;
    public static final double LEFT_SIGN = 1, RIGHT_SIGN = 1; // Match the supplied Shooter.
    public static final double PWM_MIN = 0.30, PWM_MAX = 0.70;
    public static final double SHAFT_DEG_PER_PWM = 360, GEAR_RATIO = 2; // shaft / turret
    public static final double NOMINAL_MIN_DEG = -36, NOMINAL_MAX_DEG = 36;
    public static final double BACKLASH_HALF_DEG = 0.35, SERVO_TAU_S = 0.060;
    public static final double SECONDS_PER_NS = 1e-9;

    private TurretConstants() {}
}