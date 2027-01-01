package org.firstinspires.ftc.teamcode.shooter;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.field.Field;

/**
 * Turns the turret to a point on the field ("Track") or to a fixed angle on the robot ("Hold").
 * Angles are relative to the front of the robot. Call track() once per loop.
 * @author CTRL+Z 25718
 * @version 4.0
 */
public class Turret {
    // Servo power per radian of error, per radian/s of error change, and to overcome friction
    private static final double KP = 0.38;
    private static final double KD = 0.01805;
    private static final double KF = 0.04;
    private static final double FRICTION_THRESHOLD = 0.01; // Radians. KF is not used for smaller errors

    private static final double GEAR_RATIO = 1.0 / 3.0; // Turret turns per encoder turn
    private static final double COUNTS_PER_REV = 8192.0;
    // Near the clip angle, it only goes around to the other end once the target has been across for a moment. Otherwise a target that
    // moves a little would make it turn from end to end
    private static final double CROSSING = Math.toRadians(10), CROSSING_SECONDS = 0.5;
    private static final double END_MARGIN = Math.toRadians(3); // From the clip angle, while it waits there
    private static final double CLIP_ANGLE = .5 * Math.PI; // Radians. The turret never turns across this angle

    private final CRServo leftServo;
    private final CRServo rightServo;
    private final DcMotorEx encoder; // Plugged into the port of the rightRear drive motor
    private final Follower follower;
    private final Telemetry telemetry;
    private final ElapsedTime timer;

    private String mode = "Hold";
    private final double[] target = new double[2]; // x and y on the field
    private double holdAngle; // Radians
    private double aimBias = 0; // Radians, added to the direction of the target
    private boolean counterclockwiseBlocked = false, clockwiseBlocked = false;

    private double startAngle; // Radians
    private double angle; // Radians
    private double power = 0; // Last one sent to the servos
    private double lastError = 0.0;
    private double lastTime;
    private final ElapsedTime crossingTimer = new ElapsedTime(); // Time since the target went across the clip angle

    /** @param startAngle Where the turret points right now, in degrees */
    public Turret(HardwareMap hardwareMap, Telemetry telemetry, Follower follower, double startAngle) {
        this.leftServo = hardwareMap.get(CRServo.class, "turretServoLeft");
        this.rightServo = hardwareMap.get(CRServo.class, "turretServoRight");
        this.follower = follower;
        this.telemetry = telemetry;
        this.timer = new ElapsedTime();
        this.lastTime = timer.time();

        this.encoder = hardwareMap.get(DcMotorEx.class, "rightRear");
        this.encoder.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        this.encoder.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        this.setStartPosition(startAngle * Math.PI / 180.0);
    }

    /** Stops the turret and sets the angle that belongs to encoder position 0, in radians. */
    public void setStartPosition(double startAngle) {
        leftServo.setPower(0);
        rightServo.setPower(0);
        // Same range as the reference, or the turret would make a full turn to reach the same direction
        this.startAngle = clip(startAngle, CLIP_ANGLE);
        this.angle = this.startAngle;
    }

    /** Corrects the angle that the turret has right now, in radians, for when a sensor tells it. Does not turn it. */
    void correctState(double angle) {
        startAngle += angle - this.angle;
        this.angle = angle;
    }

    /** Sets the point on the field to track: x and y in inches. */
    public void setTarget(double[] target) {
        if (target == null || target.length != 2) {
            throw new IllegalArgumentException("Turret Target Lock is Not of Valid Dimensionality");
        }
        this.target[0] = target[0];
        this.target[1] = target[1];
    }

    /**
     * Turns the turret by this much more than the odometry says while it tracks, in radians, see
     * {@link org.firstinspires.ftc.teamcode.vision.AimBias}. It still never turns across CLIP_ANGLE.
     */
    public void setAimBias(double bias) {
        aimBias = Double.isFinite(bias) ? bias : 0;
    }

    /** Stops the turret from turning in these directions, whatever tells it to. */
    void setBlocked(boolean counterclockwise, boolean clockwise) {
        counterclockwiseBlocked = counterclockwise;
        clockwiseBlocked = clockwise;
    }

    /** Sets the angle for "Hold", in degrees from 0 to 360. */
    public void setHold(double degrees) {
        degrees = Range.clip(degrees, 0.0, 360.0);
        if (!Double.isFinite(degrees)) throw new IllegalArgumentException("Turret Target Hold is Invalid");
        this.holdAngle = degrees * Math.PI / 180.0;
    }

    /** @param mode "Hold" or "Track" */
    public void setMode(String mode) {
        if (!mode.equals("Hold") && !mode.equals("Track")) {
            throw new IllegalArgumentException("Undefined Turret Mode");
        }
        if (!this.mode.equals(mode)) {
            lastError = 0.0;
            lastTime = timer.time();
        }
        this.mode = mode;
        telemetry.addData("Mode: ", mode);
    }

    /** Sends a power from -1 to 1 to both servos. Positive power decreases the angle. */
    public void setCommand(double power) {
        if (!Double.isFinite(power)) power = 0.0;
        if (counterclockwiseBlocked && power < 0 || clockwiseBlocked && power > 0) power = 0.0;
        this.power = Range.clip(power, -1.0, 1.0);
        leftServo.setPower(this.power);
        rightServo.setPower(this.power);
    }

    /** The last power sent to the servos. */
    public double getCommand() {
        return power;
    }

    /** The angle in radians, as of the last updateState(). */
    public double getState() {
        return angle;
    }

    /** Degrees from the turret to where it was last told to turn, without the sign. */
    public double getErrorDegrees() {
        return Math.abs(Math.toDegrees(lastError));
    }

    /** Degrees from the turret to the back of the robot (180), -180 to 180. The turret itself counts the back as -180. */
    public double getDegreesFromBack() {
        return Math.toDegrees(Field.wrap(angle - Math.PI));
    }

    /** Reads the encoder. The angle is not wrapped, so it is right even past CLIP_ANGLE. */
    public void updateState() {
        angle = startAngle + getUnbiasedPosRad();
    }

    /** Encoder ticks since it was reset. */
    public double getEncoderPosTicsRaw() {
        return encoder.getCurrentPosition();
    }

    /** Encoder ticks times the gear ratio. */
    public double getEncoderPosTics() {
        return encoder.getCurrentPosition() * GEAR_RATIO;
    }

    /** Radians turned since the encoder was reset. */
    public double getUnbiasedPosRad() {
        return getEncoderPosTics() / COUNTS_PER_REV * 2 * Math.PI;
    }

    /** Moves the turret toward its reference angle. Call follower.update() first. */
    public void track() {
        double reference = mode.equals("Hold") ? holdAngle : getTargetAngle();
        updateState();

        if (!Double.isFinite(reference)) { // Such as from a bad pose
            setCommand(0.0);
            telemetry.addLine("Turret stopped: invalid reference angle");
            return;
        }
        // Only the reference is wrapped, so the turret goes the long way around instead of across CLIP_ANGLE
        turnBy(waitAtEnd(clip(reference, CLIP_ANGLE)) - angle);
    }

    /** Returns the reference, or the end where the turret is while the target has only just gone across the clip angle. */
    private double waitAtEnd(double reference) {
        double high = CLIP_ANGLE - END_MARGIN, low = CLIP_ANGLE - 2 * Math.PI + END_MARGIN;
        boolean atHighEnd = angle > high - CROSSING && reference < low - END_MARGIN + CROSSING;
        boolean atLowEnd = angle < low + CROSSING && reference > high + END_MARGIN - CROSSING;
        if (!atHighEnd && !atLowEnd) crossingTimer.reset();
        if (crossingTimer.seconds() > CROSSING_SECONDS || !atHighEnd && !atLowEnd) return reference;
        return atHighEnd ? high : low;
    }

    /** Moves the turret toward an angle in radians like track(), but does not wrap it, so the turret may cross CLIP_ANGLE. */
    void turnTo(double reference) {
        updateState();
        turnBy(reference - angle);
    }

    private void turnBy(double error) {
        double time = timer.time();
        double dt = time - lastTime;
        if (dt <= 0.00001) return;
        double errorRate = (error - lastError) / dt;
        lastError = error;
        lastTime = time;

        double newPower = -KP * error - KD * errorRate + getFrictionPower(error);
        setCommand(newPower);

        telemetry.addData("Tracking Error", error);
        telemetry.addData("Filtered Derivative", errorRate);
        telemetry.addData("Motor Command", newPower);
        telemetry.addData("State Estimate", angle);
        telemetry.addData("Reference", holdAngle);
    }

    /** The direction from the robot to the target, relative to the front of the robot. */
    private double getTargetAngle() {
        Pose pose = follower.pose();
        double bearing = Math.atan2(target[1] - pose.y(), target[0] - pose.x());
        telemetry.addData("Position: ", String.format("(%.2f, %.2f, %.2f)", pose.x(), pose.y(), pose.heading()));
        telemetry.addData("Target Bearing", bearing);
        return bearing - pose.heading() + aimBias;
    }

    private static double getFrictionPower(double error) {
        if (error > FRICTION_THRESHOLD) return -KF;
        if (error < -FRICTION_THRESHOLD) return KF;
        return 0.0;
    }

    /** Wraps a finite angle into the full turn below upper, in radians. */
    private static double clip(double angle, double upper) {
        while (angle >= upper) angle -= 2 * Math.PI;
        while (angle < upper - 2 * Math.PI) angle += 2 * Math.PI;
        return angle;
    }
}
