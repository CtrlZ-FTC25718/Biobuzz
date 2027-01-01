package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/** The two servos that move the flower intake up and down. */
public class FlowerIntake {
    private static final double UP = 0.9;
    private static final double DOWN = 0.43;

    private final Servo rightServo;
    private final Servo leftServo;
    private double position = Double.NaN; // Last one sent to the servos, not where they really are

    /** Does not move it yet. */
    public FlowerIntake(HardwareMap map) {
        leftServo = map.get(Servo.class, "flowerServoLeft");
        rightServo = map.get(Servo.class, "flowerServoRight");
        leftServo.setDirection(Servo.Direction.FORWARD);
        rightServo.setDirection(Servo.Direction.REVERSE);
    }

    /** Raises it. */
    public void flowerUp() {
        setPosition(UP);
    }

    /** Lowers it. It then sticks out past the front of the robot, see {@link Robot#getFrontLength()}. */
    public void flowerDown() {
        setPosition(DOWN);
    }

    /** The last position sent to the servo, 0 to 1. */
    public double getPosition() {
        return position;
    }

    private void setPosition(double position) {
        this.position = position;
        rightServo.setPosition(position);
        leftServo.setPosition(position);
    }
}
