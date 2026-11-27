
package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import java.lang.Math;

/** Concrete Class Implementing Target Tracking Behavior.
 * @author Ragav Iyer
 * @version 3.1
 * */
public class Turret {

    // Class Constants
    private static final double KP = 0.36;
    private static final double KD = 0.02;
    private static final double KI = 0.0;

    // Identified Calibration Coefficients
    private static final double mL = -2.007090; // Replace with left regression slope

    private static final double mR = -2.012034; // Replace with right regression slope

    // Class Attributes
    private double e_prev = 0.0;
    private double e_dot_prev = 0.0;
    private double prev_timeStamp;

    private double X = 0.0;
    private double X_prev = 0.0;
    private double V_prev_left = 0.0;
    private double V_prev_right = 0.0;

    private final CRServo turretServoLeft;
    private final CRServo turretServoRight;

    private final AnalogInput leftInput;
    private final AnalogInput rightInput;

    private double[] target;
    private double holdReference;

    private final Follower odometry;
    private String mode;
    private final Telemetry sys_out;
    private final ElapsedTime timer;

    /** Creates and zeros concrete Turret object
     * @param hardwareMap Mechatronic Mapping Utility
     * */
    public Turret(HardwareMap hardwareMap, Telemetry telemetry, Follower odometry) {

        this.turretServoLeft = hardwareMap.get(CRServo.class, "turretServoLeft");
        this.turretServoRight = hardwareMap.get(CRServo.class, "turretServoRight");

        this.leftInput = hardwareMap.get(AnalogInput.class, "leftTurretVoltage");
        this.rightInput = hardwareMap.get(AnalogInput.class, "rightTurretVoltage");

        this.odometry = odometry;
        this.mode = "Hold";
        this.target = new double[2];
        this.sys_out = telemetry;

        this.e_prev = 0.0;
        this.timer = new ElapsedTime();
        this.prev_timeStamp = timer.time();
    }

    /** Set start position.
     * @param startAngle Angular start position (Radians)
     */
    public void setStartPosition(double startAngle) {
        this.turretServoLeft.setPower(0); // VERY IMPORTANT: ALL ANGLE MEASUREMENTS MUST COME AFTER THIS
        this.turretServoRight.setPower(0);

        this.V_prev_left = this.leftInput.getVoltage();
        this.V_prev_right = this.rightInput.getVoltage();

        this.X_prev = startAngle;
        this.X = startAngle;

        this.setHold(startAngle);
    }

    /** Helper method for wrapping angular position.
     * @param angle Angular position (Radians)
     * @return Wrapped angle [-pi, pi]
     * */
    private double wrapAngle(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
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

    /** Setter method for target hold position
     * @param target double Target angle (IN RADIANS)
     * */
    public void setHold(double target) throws IllegalArgumentException {

        if (!Double.isFinite(target)) {
            throw new IllegalArgumentException("Turret Target Hold is Invalid");
        } else {
            this.holdReference = target;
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
    public void setCommand(double u) throws IllegalArgumentException {

        if (!Double.isFinite(u)) {
            u = 0.0;
        }

        u = Range.clip(u, -1.0, 1.0);

        turretServoLeft.setPower(u);
        turretServoRight.setPower(u);
    }

    /**
     * Getter method for computing transient tracking error.
     * Selects the longer angular path if either sensor
     * is predicted to cross its voltage clipping boundary.
     * @param mode String input for hold or tracking behavior
     * @return e Double error (radians)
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

        double state = this.getState();

        // Calculate Shortest Angular Error
        double error = wrapAngle(reference - state);

        // Predict Sensor Voltages at the Requested Position
        double deltaVleft_pred = error / this.mL;
        double deltaVright_pred = error / this.mR;

        double leftPredicted = this.V_prev_left + deltaVleft_pred;
        double rightPredicted = this.V_prev_right + deltaVright_pred;

        // Determine Whether Either Sensor Would Clip
        boolean leftClips =
                leftPredicted > 3.3 || leftPredicted < 0;

        boolean rightClips =
                rightPredicted > 3.3 || rightPredicted < 0;

        // Take the Longer Angular Path if Either Sensor Would Clip
        if (leftClips || rightClips) {

            if (error > 0) {
                error -= 2.0 * Math.PI;
            } else if (error < 0) {
                error += 2.0 * Math.PI;
            }
        }

        return error;
    }

    /**
     * Update method for turret angle.
     * Independently estimates angular position using both analog sensors.
     * @return double Current turret angle [0, 2pi] radians
     */
    public void updateState() {

        // Read Analog Sensor Voltages
        double leftReading = this.leftInput.getVoltage();
        double rightReading = this.rightInput.getVoltage();

        double deltaLeft = leftReading - this.V_prev_left;
        double deltaRight = rightReading - this.V_prev_right;

        double leftEstimate = this.X_prev + this.mL * deltaLeft;
        double rightEstimate = this.X_prev + this.mR * deltaRight;

        double X;
        if (Math.abs(deltaLeft - deltaRight) > 2) {
            if (Math.abs(deltaLeft) > Math.abs(deltaRight)) {
                // Case where left servo clipped, rely on right estimate
                X = rightEstimate;

            } else {
                // Case where right servo clipped, rely on left estimate
                X = leftEstimate;
            }
        } else {
            X = (rightEstimate + leftEstimate) / 2.0;
        }

        // Wrap Angular Position to [0, 2pi]
        X %= 2.0 * Math.PI;

        if (X < 0) {
            X += 2.0 * Math.PI;
        }

        this.X_prev = X;
        this.V_prev_left = leftReading;
        this.V_prev_right = rightReading;

        this.X = X;
    }

    /** Getter method for current state.
     * @return X double for current relative turret angle.
     */
    public double getState() {
        return this.X;
    }

    /** Update for tracking target with non-default hold
     * @throws IllegalArgumentException for invalid servo position calculation
     * */
    public void track() throws IllegalArgumentException {

        double e = this.getError(this.mode);

        double curr_timeStamp = this.timer.time();
        double dt = curr_timeStamp - prev_timeStamp;

        if (dt <= 0.001) return;

        // Raw Angular Error Derivative
        double e_dot_raw = wrapAngle(e - this.e_prev) / dt;

        // First-Order Derivative Filter
        double alpha = 0.125;
        double e_dot = alpha * e_dot_raw + (1.0 - alpha) * this.e_dot_prev;

        // PD Controller
        double u = -KP * e - KD * e_dot;

        this.e_prev = e;
        this.e_dot_prev = e_dot;
        this.prev_timeStamp = curr_timeStamp;

        this.setCommand(Range.clip(u, -1.0, 1.0));

        this.sys_out.addData("Tracking Error", e);
        this.sys_out.addData("Filtered Derivative", e_dot);
        this.sys_out.addData("Motor Command", u);
    }
}
