package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * One goBILDA RGB light per ball slot: red without a ball, green with one, purple with one while able to shoot.
 * The light at the back shows how many slots are filled from the first one on. SetupWarning makes them all blink.
 */
public class RGBIndicators {
    // The lights are controlled like servos, and the position sets the color
    private static final double RED = 0.29; // goBILDA lists 0.277, but the light turns off just below that
    private static final double ORANGE = 0.333;
    private static final double YELLOW = 0.388;
    private static final double GREEN = 0.5;
    private static final double AZURE = 0.555;
    private static final double BLUE = 0.611;
    private static final double OFF = 0;
    private static final double PURPLE = 0.7; // goBILDA lists violet as 0.722, but the light turns white just above that

    private static final int SLOTS = 4;
    private final Servo[] slotLights = new Servo[SLOTS];
    private final Servo backLight;
    private final Intake intake;

    /** @param intake Tells which slots have a ball */
    public RGBIndicators(HardwareMap map, Intake intake) {
        for (int i = 0; i < SLOTS; i++) slotLights[i] = map.get(Servo.class, "ball" + (i + 1) + "RGB");
        backLight = map.get(Servo.class, "backRGB");
        this.intake = intake;
    }

    /** Call once per loop, after intake.update() or intake.updateBallCount(). */
    public void update(boolean canShoot) {
        double ballColor = canShoot ? PURPLE : GREEN;
        for (int i = 0; i < SLOTS; i++) slotLights[i].setPosition(intake.hasBall(i + 1) ? ballColor : RED);
        backLight.setPosition(getBackColor());
    }

    /** Instead of update(): all lights in the same color, orange or red. */
    public void showWarning(boolean orange) {
        for (Servo light : slotLights) light.setPosition(orange ? ORANGE : RED);
        backLight.setPosition(orange ? ORANGE : RED);
    }

    /** Instead of update(): all lights red or blue, or off. */
    public void showFlash(boolean red, boolean on) {
        double color = !on ? OFF : red ? RED : BLUE;
        for (Servo light : slotLights) light.setPosition(color);
        backLight.setPosition(color);
    }

    private double getBackColor() {
        if (!intake.hasBall(1)) return RED;
        if (!intake.hasBall(2)) return YELLOW;
        if (!intake.hasBall(3)) return ORANGE;
        if (!intake.hasBall(4)) return AZURE;
        return GREEN;
    }
}
