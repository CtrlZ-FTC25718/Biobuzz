package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * FTC hardware adapter. Pass the odometry coordinates from your PedroPathing loop.
 * @author Ariel Fu
 * @version 2.1
 */
public final class FtcTurret implements AutoCloseable {
    private final TurretAligner aligner = new TurretAligner();
    private final HardwareMap hardware;
    private final Servo left, right;
    private final Limelight3A limelight;
    private double lastFrameTimestamp = Double.NaN;

    /** Starts polling the configured Limelight AprilTag pipeline. */
    public FtcTurret(HardwareMap hardware) {
        this.hardware = hardware;
        left = hardware.get(Servo.class, TurretConstants.LEFT_SERVO);
        right = hardware.get(Servo.class, TurretConstants.RIGHT_SERVO);
        limelight = hardware.get(Limelight3A.class, TurretConstants.LIMELIGHT);
        limelight.pipelineSwitch(TurretConstants.LIMELIGHT_PIPELINE);
        writeServos();
        limelight.start();
    }

    /** Updates the estimator using the gray-box model for turret angle. */
    public TurretAligner.State update(double x, double y, double headingRad) {
        return update(x, y, headingRad, Double.NaN);
    }

    /** Updates the loop using an optional calibrated turret angle in degrees from neutral. */
    public TurretAligner.State update(double x, double y, double headingRad, double measuredTurretDeg) {
        LLResult result = limelight.getLatestResult();
        long now = System.nanoTime();
        aligner.measure(now, batteryVolts(), x, y, headingRad, measuredTurretDeg);
        aligner.expire(now);
        writeServos();
        boolean newFrame = isNewFrame(result);
        List<TurretAligner.Tag> detectedTags =
                result == null ? Collections.emptyList() : tags(result);

        boolean accepted = false;

        if (newFrame) {
            accepted = aligner.frame(
                    result.getControlHubTimeStampNanos(),
                    now,
                    detectedTags);

        }

        if (accepted) {
            writeServos();
        }

        return aligner.state();
    }

    /** Updates vision or applies a D-pad override when odometry is unavailable. */
    public TurretAligner.State updateWithoutOdometry(int direction) {
        if (direction == 0) return update(Double.NaN, Double.NaN, Double.NaN);
        aligner.measure(System.nanoTime(), batteryVolts(), Double.NaN, Double.NaN, Double.NaN, Double.NaN);
        double step = TurretConstants.MANUAL_PWM_STEP * TurretConstants.SHAFT_DEG_PER_PWM;
        aligner.nudge(Integer.signum(direction) * step / TurretConstants.GEAR_RATIO);
        writeServos();
        return aligner.state();
    }

    private boolean isNewFrame(LLResult result) {
        if (result == null || result.getPipelineIndex() != TurretConstants.LIMELIGHT_PIPELINE) return false;
        double timestamp = result.getTimestamp();
        if (!Double.isFinite(timestamp) || timestamp == lastFrameTimestamp) return false;
        lastFrameTimestamp = timestamp;
        return true;
    }

    public boolean debugNewFrame() {
        LLResult result = limelight.getLatestResult();
        return isNewFrame(result);
    }

    private double batteryVolts() {
        double minimum = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardware.voltageSensor) {
            double voltage = sensor.getVoltage();
            if (voltage > 0) minimum = Math.min(minimum, voltage);
        }
        return Double.isFinite(minimum) ? minimum : Double.NaN;
    }

    private static List<TurretAligner.Tag> tags(LLResult result) {
        if (!result.isValid()) return Collections.emptyList();
        List<TurretAligner.Tag> tags = new ArrayList<>();
        for (FiducialResult fiducial : result.getFiducialResults()) {
            double bearing = fiducial.getTargetXDegrees();
            if (Math.abs(bearing) < 90) tags.add(new TurretAligner.Tag(
                    fiducial.getFiducialId(), Math.tan(Math.toRadians(bearing)), 1));
        }
        return tags;
    }

    private void writeServos() {
        left.setPosition(aligner.servoPosition(true));
        right.setPosition(aligner.servoPosition(false));
    }

    // DEBUG ACCESSORS

    public LLResult debugLatestResult() {
        return limelight.getLatestResult();
    }

    public double debugLastFrameTimestamp() {
        return lastFrameTimestamp;
    }

    /** Stops Limelight polling at OpMode shutdown. */
    @Override public void close() { limelight.stop(); }
}