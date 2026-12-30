package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import java.lang.Math;

/** Concrete Class Implementing Target Tracking Behavior.
 * @author CTRL+Z 25718
 * @version 4.0
 * */
public class Turret {
//public class Turret extends Intake {

    // Class Constants
    /*private static final double KP = 0.38;
    private static final double KD = 0.03;
    private static final double KI = 0.0;
    private static final double KF = 0.02;
    private static final double feedForwardThreshold = 0.03;*/

    private static final double KP = 0.38;
    private static final double KD = 0.01805;
    private static final double KI = 0;
    private static final double KF = 0.04;
    private static final double feedForwardThreshold = 0.01;

    // Identified Calibration Coefficients
    private static final double turretToEncoder = 1.0 / 3.0; // Turret-to-Encoder Gear Ratio
    private static final double COUNTS_PER_REV = 8192.0; // Encoder Counts per Revolution

    private static final double CLIP_ANGLE = .5 * Math.PI; // Clip Line in Radians. Turret range is [CLIP_ANGLE - 2 PI, CLIP_ANGLE)

    // Class Attributes
    private double e_prev = 0.0;
    private double e_dot_prev = 0.0;
    private double e_cumulative = 0.0;
    private double e_cumulative_prev = 0.0;
    private double prev_timeStamp;

    private double X = 0.0; //turret angle
    private double X_prev = 0.0;
    private double startAngle = 0;

    private final CRServo turretServoLeft;
    private final CRServo turretServoRight;
    private double command = 0; // Last power sent to the servos

    private double[] target; //only xy
    private double holdReference;

    private final Follower odometry;
    private String mode;
    private final Telemetry sys_out;
    private final ElapsedTime timer;
    private final DcMotorEx encoder;

    /** Creates and zeros concrete Turret object
     * @param hardwareMap Mechatronic Mapping Utility
     * @param startAngle Initial angle of the turret (degrees)
     * @param odometry Odometry object for robot pose estimation
     * @param telemetry Telemetry object for logging
     * */
    public Turret(HardwareMap hardwareMap, Telemetry telemetry, Follower odometry, double startAngle) {
//        super(hardwareMap);
        this.turretServoLeft = hardwareMap.get(CRServo.class, "turretServoLeft");
        this.turretServoRight = hardwareMap.get(CRServo.class, "turretServoRight");

        this.odometry = odometry;
        this.mode = "Hold";
        this.target = new double[2];
        this.sys_out = telemetry;

        this.e_prev = 0.0;
        this.timer = new ElapsedTime();
        this.prev_timeStamp = timer.time();

        this.encoder = hardwareMap.get(DcMotorEx.class, "rightRear");

        this.encoder.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        this.encoder.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        this.setStartPosition(startAngle * Math.PI / 180.0);
    }

    /** Set start position.
     * @param startAngle Angular start position (Radians)
     */
    public void setStartPosition(double startAngle) {
        // Same range as the reference, or the turret would make a full turn to reach the same direction
        startAngle = clip(startAngle, CLIP_ANGLE);

        this.turretServoLeft.setPower(0); // VERY IMPORTANT: ALL ANGLE MEASUREMENTS MUST COME AFTER THIS
        this.turretServoRight.setPower(0);

        this.startAngle = startAngle;

        this.X_prev = startAngle;
        this.X = startAngle;

    }

    /** Setter method for target position
     * @param target double[2] Indicating target coordinate
     * @throws IllegalArgumentException for invalid target dimensionality
     * */
    public void setTarget(double[] target) throws IllegalArgumentException {

        if (target == null || target.length != 2) {
            throw new IllegalArgumentException("Turret Target Lock is Not of Valid Dimensionality");
        } else {
            this.target[0] = target[0];
            this.target[1] = target[1];
        }
    }

    /** Getter method for target position */
    public double[] getTarget() {
        return this.target;
    }

    /** Setter method for target hold position
     * @param target double Target angle (IN RADIANS)
     * */
    public void setHold(double target) throws IllegalArgumentException {
        target = Range.clip(target,0.0,360.0);
        if (!Double.isFinite(target)) {
            throw new IllegalArgumentException("Turret Target Hold is Invalid");
        } else {
            this.holdReference = target*Math.PI/180.0;
        }
    }

    /** Setter method turret mode
     * @param mode String -- Must be "Hold" or "Track"
     * */
    public void setMode(String mode) throws IllegalArgumentException {

        if (!mode.equals("Hold") && !mode.equals("Track")) {
            throw new IllegalArgumentException("Undefined Turret Mode");
        }

        if (!this.mode.equals(mode)) {
            e_prev = 0.0;
            prev_timeStamp = timer.time();
        }

        this.mode = mode;
        this.sys_out.addData("Mode: ", this.mode);
    }

    /** Setter method for issuing command signal
     * @param u Angular power cmd
     * */
    public void setCommand(double u) {

        if (!Double.isFinite(u)) {
            u = 0.0;
        }

        u = Range.clip(u, -1.0, 1.0);

        this.command = u;
        turretServoLeft.setPower(u);
        turretServoRight.setPower(u);
    }

    /** Getter method for the last power sent to both servos */
    public double getCommand() {
        return this.command;
    }

    /** Helper Method for Clipping Angle to Range [upper - 2 PI, upper)
     * @param x Input Angle [Radians] for Clipping, must be finite
     * @param upper Upper Angle [Radians] for Clipping
     * @return Clipped Angle 
    */
    public double clip(double x, double upper) {
        if (x < upper && x >= (upper - 2 * Math.PI)) {
            return x;
        } else {
            if (x >= upper) {
                return clip(x - 2 * Math.PI, upper);
            } else {
                return clip(x + 2 * Math.PI, upper);
            }
        }
    }

    /**
     * Getter method for computing transient tracking error.
     * Selects the longer angular path if the shorter one
     * would cross the clip line.
     * @param mode String input for hold or tracking behavior
     * @return e Double error (radians), NaN if the reference is invalid (e.g. bad pose)
     */
    private double getError(String mode) {

        double reference;

        if (mode.equals("Hold")) {

            reference = this.holdReference;

        } else if (mode.equals("Track")) {

            double theta_r = this.odometry.pose().heading();
            double x = this.odometry.pose().x();
            double y = this.odometry.pose().y();

            double x_c = this.target[0];
            double y_c = this.target[1];

            // Target displacement in field coordinates
            double dx = x_c - x;
            double dy = y_c - y;

            // Field-relative target bearing
            double bearing = Math.atan2(dy, dx);

            // Convert to robot-relative turret reference
            reference = bearing - theta_r;

            this.sys_out.addData("Position: ",
                    String.format("(%.2f, %.2f, %.2f)", x, y, theta_r));

            this.sys_out.addData("Target Bearing", bearing);

        } else {
            throw new IllegalArgumentException("Undefined Turret Mode");
        }

        // Update Current Turret Position
        this.updateState();

        // Clipping never ends for non-finite angles
        if (!Double.isFinite(reference)) {
            return Double.NaN;
        }

        // Only the reference is wrapped. The state is not, so the error never crosses the clip line.
        return clip(reference, CLIP_ANGLE) - this.getState();
    }

    /** Getter method for raw encoder position
     * @return double Current encoder position
     */
    public double getEncoderPosTicsRaw(){ //New
        return(this.encoder.getCurrentPosition());
    }

    /** Getter method for encoder position in ticks
     * @return double Current encoder position in ticks
     */
    public double getEncoderPosTics(){ //New
        return(this.encoder.getCurrentPosition()*turretToEncoder);
    }

    /** Getter method for unbiased turret position in radians
     * @return double Current unbiased turret angle in radians
     */
    public double getUnbiasedPosRad() {
        return (this.encoder.getCurrentPosition() * turretToEncoder) / COUNTS_PER_REV * 2 * Math.PI;
    }

    /**
     * Update method for turret angle.
     * Not wrapped, so the turret's true position is known even past the clip line.
     */
    public void updateState() {

        this.X_prev = this.X;
        this.X = this.startAngle + this.getUnbiasedPosRad();
    }

    /** Getter method for current state.
     * @return X double for current absolute turret angle relative to robot.
     */
    public double getState() {
        return this.X;
    }

    /** Update for tracking target with non-default hold
     * @throws IllegalArgumentException for invalid servo position calculation
     * */
    public void track() throws IllegalArgumentException {

        double e = this.getError(this.mode);

        // Stop rather than move on an invalid angle
        if (!Double.isFinite(e)) {
            this.setCommand(0.0);
            this.sys_out.addLine("Turret stopped: invalid reference angle");
            return;
        }

        double curr_timeStamp = this.timer.time();
        double dt = curr_timeStamp - prev_timeStamp;

        if (dt <= 0.00001) return;

        // Raw Angular Error Derivative
        double e_dot_raw = (e - this.e_prev) / dt;

        // First-Order Derivative Filter
        double alpha = 1;
        double e_dot = alpha * e_dot_raw + (1.0 - alpha) * this.e_dot_prev;

        // Raw Angular Error Integral
        this.e_cumulative += e * dt;

        // First-Order Integral Filter
        double beta = 1;
        double e_integral = beta * this.e_cumulative + (1.0 - beta) * this.e_cumulative_prev;

        // Feedforward Compensator
        double u_ff;
        if (e > feedForwardThreshold) {
            u_ff = -KF;
        } else if (e < - feedForwardThreshold) {
            u_ff = KF;
        } else {
            u_ff = 0.0;
        }

        // Lead Lag Compensator Law
        double u = -KP * e - KD * e_dot - KI * e_integral + u_ff;



        this.e_prev = e;
        this.e_dot_prev = e_dot;
        this.prev_timeStamp = curr_timeStamp;
        this.e_cumulative_prev = e_integral;

        this.setCommand(Range.clip(u, -1.0, 1.0));

        this.sys_out.addData("Tracking Error", e);
        this.sys_out.addData("Filtered Derivative", e_dot);
        this.sys_out.addData("Motor Command", u);
        this.sys_out.addData("State Estimate", this.X);
        this.sys_out.addData("Reference", this.holdReference);
    }
}