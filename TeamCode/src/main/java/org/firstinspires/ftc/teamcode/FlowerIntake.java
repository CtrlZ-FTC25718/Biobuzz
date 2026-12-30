package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class FlowerIntake {
    private static Servo flowerServoRight;
    private static Servo flowerServoLeft;

    private static final double FLOWER_UP = 1; //example
    private static final double FLOWER_DOWN = 0.43; //example

    public FlowerIntake(HardwareMap map){
        flowerServoLeft =map.get(Servo.class, "flowerServoLeft");
        flowerServoRight =map.get(Servo.class, "flowerServoRight");

        flowerServoLeft.setDirection(Servo.Direction.FORWARD);
        flowerServoRight.setDirection(Servo.Direction.REVERSE);
    }

    private double position = Double.NaN; // Last one sent to the servos, not where they really are

    public void setFlowerPosition(double position){
        this.position = position;
        flowerServoRight.setPosition(position);
        flowerServoLeft.setPosition(position);
    }

    public double getPosition(){
        return position;
    }

    public void flowerUp(){
        setFlowerPosition(FLOWER_UP);
    }

    public void flowerDown(){
        setFlowerPosition(FLOWER_DOWN);
    }


}
