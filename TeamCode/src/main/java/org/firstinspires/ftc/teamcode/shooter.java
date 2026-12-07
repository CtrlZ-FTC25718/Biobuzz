package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import java.lang.Math;

// Team CTRL+Z 25718
public class shooter {

    private static DcMotor shooterMotor;
    private static DcMotor feederMotor;
    private boolean shooterOn = false;
    private boolean feederOn = false;
    private double shooterPower = 0;
    private double feederPower = 0;
    private int feederDirection = 1;

    private static final double KP = 0.70, KI = 2.0, KD = 0.01;

    // Constructor
    public shooter(HardwareMap hardwareMap) {
        // Define shooterMotor
        shooterMotor = hardwareMap.get(DcMotor.class, "shooterMotor");
        shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Define feederMotor
        feederMotor = hardwareMap.get(DcMotor.class, "feederMotor");
        feederMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        feederMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void setShooterState(){
        shooterOn = shooterPower > 0;
    }

    public void setFeederState(){
        feederOn = feederPower != 0;
    }
    public void setShooterPower(double newPower){
        shooterPower = Range.clip(newPower,0,1);

    }

    public void setFeederPower(double newPower){
        feederPower = Range.clip(newPower, -1,1);
    }

    public void setFeederDirection(int newDirection){
        // +1 = Feed to shooterMotor; -1 Keep in tunnel
        feederDirection = newDirection;
    }

    public void updateShooter() {
        //Set Power
        shooterMotor.setPower(shooterPower);

        // Set feeder Power and Direction
        feederMotor.setPower(feederPower * feederDirection);

        // Set states
        setShooterState();
        setFeederState();
    }

}