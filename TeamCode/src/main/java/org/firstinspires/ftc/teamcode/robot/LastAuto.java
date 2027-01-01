package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.GameState;

/**
 * What an auto leaves for TeleOp, in static variables. They stay when the OpMode changes, but are lost when the Robot
 * Controller app restarts or the robot is turned off. TeleOp then has to find its position with the camera.
 */
class LastAuto {
    private static final double MAX_AGE = 300; // Seconds. An older position is probably from another match

    private static Pose pose; // Null if there is none
    private static boolean isRed;
    private static GameState gameState;
    private static long savedAt; // System.nanoTime()

    private LastAuto() {
    }

    /** Call in every loop of an auto, so that the last call has the position at the end. */
    static void save(Pose newPose, boolean red, GameState state) {
        if (!Double.isFinite(newPose.x()) || !Double.isFinite(newPose.y()) || !Double.isFinite(newPose.heading())) return;
        pose = newPose;
        isRed = red;
        gameState = state;
        savedAt = System.nanoTime();
    }

    /** For when the robot drives without an auto, as the position is then wrong. */
    static void clear() {
        pose = null;
    }

    /** Whether an auto ended in the last MAX_AGE seconds, and nothing has driven the robot since. */
    static boolean exists() {
        return pose != null && (System.nanoTime() - savedAt) / 1e9 < MAX_AGE;
    }

    static Pose getPose() {
        return pose;
    }

    static boolean isRed() {
        return isRed;
    }

    /** Which side was up, or null if the auto did not know. */
    static GameState getGameState() {
        return gameState;
    }
}
