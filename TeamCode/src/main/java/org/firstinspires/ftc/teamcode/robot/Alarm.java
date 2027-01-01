package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Tells the drivers with the lights that something is wrong:
 * <ul><li>Red and orange in turn, and the gamepads rumble: the drivers have to do something.</li>
 * <li>Flashing blue: the turret has corrected its aim a little.</li>
 * <li>Flashing red: it has corrected its aim by a lot.</li></ul>
 */
public class Alarm {
    private static final double BLINK_SECONDS = 0.3; // For each color
    private static final double SECONDS = 4;
    private static final double RUMBLE_PAUSE = 2; // Seconds from one rumble to the next
    private static final int RUMBLE_MS = 500;

    private final RGBIndicators indicators;
    private final ElapsedTime timer = new ElapsedTime();
    private double lastRumble = -RUMBLE_PAUSE;
    private double endTime = 0; // Of start(), by the timer
    private double flashEndTime = 0; // Of flash()
    private boolean flashRed;

    /** @param indicators The lights that blink */
    Alarm(RGBIndicators indicators) {
        this.indicators = indicators;
    }

    /** Blinks red and orange for 4 seconds, and rumbles if the OpMode calls update(). */
    public void start() {
        endTime = timer.seconds() + SECONDS;
    }

    /** Flashes for 4 seconds in one color, without rumbling. start() goes first. */
    void flash(boolean red) {
        flashRed = red;
        flashEndTime = timer.seconds() + SECONDS;
    }

    /** Sets the lights if there is something to tell. Returns false if they can show the balls. */
    boolean updateLights() {
        if (timer.seconds() < endTime) indicators.showWarning(isFirstHalf());
        else if (timer.seconds() < flashEndTime) indicators.showFlash(flashRed, isFirstHalf());
        else return false;
        return true;
    }

    /** Call once per loop, for the rumbling. */
    public void update(Gamepad gamepad1, Gamepad gamepad2) {
        if (timer.seconds() < endTime) rumble(gamepad1, gamepad2);
    }

    /** Blinks and rumbles for as long as it is called in every loop, without start(). For init. */
    public void signal(Gamepad gamepad1, Gamepad gamepad2) {
        indicators.showWarning(isFirstHalf());
        rumble(gamepad1, gamepad2);
    }

    /** Of a blink, so which of its two colors is next. */
    private boolean isFirstHalf() {
        return (int) (timer.seconds() / BLINK_SECONDS) % 2 == 0;
    }

    private void rumble(Gamepad gamepad1, Gamepad gamepad2) {
        if (timer.seconds() - lastRumble < RUMBLE_PAUSE) return;
        lastRumble = timer.seconds();
        gamepad1.rumble(RUMBLE_MS);
        gamepad2.rumble(RUMBLE_MS);
    }
}
