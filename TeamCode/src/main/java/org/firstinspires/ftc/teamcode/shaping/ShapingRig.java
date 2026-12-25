package org.firstinspires.ftc.teamcode.shaping;

import android.os.Environment;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.Intake;

import java.io.File;
import java.util.List;

/** Hardware, graphs and result files shared by the shaping OpModes. */
class ShapingRig {
    private static final File FOLDER =
            new File(Environment.getExternalStorageDirectory(), "FIRST/data");
    static final File MODEL_FILE = new File(FOLDER, "ShooterModel.txt");
    static final File BASELINE_FILE = new File(FOLDER, "ShooterBaseline.csv");
    static final File SHAPED_RUN_FILE = new File(FOLDER, "ShooterShapedRun.csv");
    static final File REFERENCE_FILE = new File(FOLDER, "ShooterReference.csv");

    private final DcMotorEx shooterMotor;
    private final DcMotorEx feederMotor;
    private final Intake intake;
    private final HardwareMap hardwareMap;
    private final FtcDashboard dashboard = FtcDashboard.getInstance();

    ShapingRig(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
        FOLDER.mkdirs();

        // One bulk read per loop instead of one read per sensor, for a faster sample rate
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        shooterMotor.setDirection(DcMotor.Direction.REVERSE);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        feederMotor = hardwareMap.get(DcMotorEx.class, "feederMotor");
        feederMotor.setDirection(DcMotor.Direction.REVERSE);
        feederMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake = new Intake(hardwareMap);
        dashboard.setTelemetryTransmissionInterval(50);
    }

    double getVelocity() {
        return shooterMotor.getVelocity();
    }

    /** Open loop power, bypassing the velocity controller. */
    void setShooterPower(double power) {
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor.setPower(power);
    }

    void startVelocityControl(double p, double f) {
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(p, 0, 0, f));
    }

    void setShooterVelocity(double velocity) {
        shooterMotor.setVelocity(velocity);
    }

    /** Runs the feeder and intake together. A feeder power of 0 stops both. */
    void setFeed(double feederPower) {
        feederMotor.setPower(feederPower);
        intake.setIntakeOn(feederPower != 0);
        intake.updateIntake();
    }

    int updateBallCount() {
        intake.updateIntake();
        return intake.getBallCount();
    }

    void stop() {
        setFeed(0);
        setShooterPower(0);
    }

    double getBatteryVoltage() {
        return hardwareMap.voltageSensor.iterator().next().getVoltage();
    }

    /**
     * Draws a chart on the Dashboard Field view, where it stays until redrawn.
     * @param runs Individual runs, drawn in grey
     * @param average Their average, drawn in blue
     * @param baseline Drawn in orange for comparison, or null
     */
    void drawChart(List<ShooterRun> runs, ShooterRun average, ShooterRun baseline) {
        TelemetryPacket packet = new TelemetryPacket(false);
        RunChart.draw(packet.fieldOverlay(), runs, average, baseline);
        dashboard.sendTelemetryPacket(packet);
    }

    /** Sends name, value pairs to the Dashboard graphs. */
    void plot(Object... namesAndValues) {
        TelemetryPacket packet = new TelemetryPacket(false);
        for (int i = 0; i < namesAndValues.length; i += 2) {
            packet.put((String) namesAndValues[i], namesAndValues[i + 1]);
        }
        dashboard.sendTelemetryPacket(packet);
    }
}
