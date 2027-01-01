
package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

/** An older turret controller, not used by the robot. Its positive power turns the other way than in {@link org.firstinspires.ftc.teamcode.shooter.Turret}. */
public class TurretWithEncoder {

    // Turret control constants
    private static final double MAX_ANGLE = 360.0;
    private static final double MIN_ANGLE = 0.0;

    private static final double Kp = 0.005;
    private static final double MIN_POWER = 0.08;
    private static final double ANGLE_TOLERANCE = 1.0;

    // Turret objects
    private final CRServo turretServoLeft;
    private final CRServo turretServoRight;
    private final DcMotorEx encoder;

    // Set Encoder parameters
    static final double COUNTS_PER_REV = 8192.0;

    static final double encoderGearRatio = (25.0/75.0);

    /** Creates and zeros concrete Turret object
     * @param hardwareMap Mechatronic Mapping Utility
     * */
    public TurretWithEncoder(HardwareMap hardwareMap) {

        this.turretServoLeft = hardwareMap.get(CRServo.class, "turretServoLeft");
        this.turretServoRight = hardwareMap.get(CRServo.class, "turretServoRight");

        // Treat the encoder like it is a motor
        // The encoder is plugged into port 03 on the Control Hub. This is the Right Rear Motor
        this.encoder = hardwareMap.get(DcMotorEx.class,"rightRear");
        // Reset the Encoder Tic Count
        this.encoder.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        this.encoder.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        this.turretServoLeft.setPower(0.0);
        this.turretServoRight.setPower(0.0);
    }

    /** @param power -1 to 1, for both servos */
    public void turnTurret(double power){
        this.turretServoLeft.setPower(Range.clip(power, -1.0,1.0));
        this.turretServoRight.setPower(Range.clip(power,-1.0, 1.0));
    }

    /** Encoder ticks since it was reset. */
    public double getTurretPosTicsRaw(){
        return(this.encoder.getCurrentPosition());
    }
    /** Encoder ticks times the gear ratio. */
    public double getTurretPosTics(){
        return(this.encoder.getCurrentPosition()*encoderGearRatio);
    }

    /** Degrees turned since the encoder was reset. */
    public double getTurretPosDeg() {
        return (this.encoder.getCurrentPosition() * encoderGearRatio) / COUNTS_PER_REV * 360.0;
    }

    /**
     * Moves turret toward a target angle.
     * Never crosses the 0/360 degree hard stops.
     *
     * @param targetAngle Target angle (0-360 degrees)
     * @return true when turret reaches target
     */
    public boolean moveTurretToAngle(double targetAngle) {

        // Keep target within physical limits
        targetAngle = Range.clip(targetAngle, MIN_ANGLE, MAX_ANGLE);

        double currentAngle = getTurretPosDeg();

        // Calculate direct angular error (NO wrapping)
        double error = targetAngle - currentAngle;

        // Stop when target is reached
        if (Math.abs(error) <= ANGLE_TOLERANCE) {
            turnTurret(0);
            return true;
        }

        // Proportional power
        double power = Kp * error;

        // Prevent very small power from being insufficient to move
        if (Math.abs(power) < MIN_POWER) {
            power = Math.signum(power) * MIN_POWER;
        }

        // Limit power
        power = Range.clip(power, -0.25, 0.25);

        // Hard stop protection
        if (currentAngle <= MIN_ANGLE && power < 0) {
            power = 0;
        }

        if (currentAngle >= MAX_ANGLE && power > 0) {
            power = 0;
        }

        turnTurret(power);

        return false;
    }
}
