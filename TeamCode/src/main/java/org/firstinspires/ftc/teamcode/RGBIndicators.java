package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/** One goBILDA RGB indicator light per ball slot: red without a ball in the slot, green with one, purple with one while able to shoot. */
public class RGBIndicators {
    private static Servo ball1RGB;
    private static Servo ball2RGB;
    private static Servo ball3RGB;
    private static Servo ball4RGB;
    private static Servo backRGB;

    // The lights are controlled like servos, and the position sets the color
    private static final double RED = 0.29; // goBILDA lists 0.277, but the light turns off just below that
    private static final double GREEN = 0.5;
    private static final double PURPLE = 0.7; // goBILDA lists violet as 0.722, but the light turns white just above that
    private static final double ORANGE = 0.333; //two ball color
    private static final double AZURE = 0.555; //tree ball color
    private static final double YELLOW = 0.388; //one ball color

    private final Intake intake; // Has the break beam sensors

    public RGBIndicators(HardwareMap map, Intake intake){
        ball1RGB = map.get(Servo.class, "ball1RGB");
        ball2RGB = map.get(Servo.class, "ball2RGB");
        ball3RGB = map.get(Servo.class, "ball3RGB");
        ball4RGB = map.get(Servo.class, "ball4RGB");
        backRGB = map.get(Servo.class,"backRGB");

        this.intake = intake;
    }

    private void setIndicator(Servo indicator, boolean hasBall, boolean canShoot){
        indicator.setPosition(!hasBall ? RED : canShoot ? PURPLE : GREEN);
    }

    private void setBackIndicator(Servo indicator, boolean hasBall1, boolean hasBall2, boolean hasBall3, boolean hasBall4){
        indicator.setPosition(!hasBall1 ? RED: !hasBall2? YELLOW : !hasBall3? ORANGE: !hasBall4? AZURE : GREEN);
    }
    /** Call once per loop, after intake.updateIntake() or intake.updateBallCount(). */
    public void updateIndicators(boolean canShoot){
        setIndicator(ball1RGB, intake.hasBall(1), canShoot);
        setIndicator(ball2RGB, intake.hasBall(2), canShoot);
        setIndicator(ball3RGB, intake.hasBall(3), canShoot);
        setIndicator(ball4RGB, intake.hasBall(4), canShoot);
        setBackIndicator(backRGB,intake.hasBall(1),intake.hasBall(2),intake.hasBall(3),intake.hasBall(4));
    }
}
