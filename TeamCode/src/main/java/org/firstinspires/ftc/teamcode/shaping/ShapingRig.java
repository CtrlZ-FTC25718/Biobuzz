package org.firstinspires.ftc.teamcode.shaping;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.Intake;

import java.util.List;

/** Hardware and graphs shared by the shaping OpModes. */
class ShapingRig {
    private final DcMotorEx shooterMotor;
    private final DcMotorEx feederMotor;
    private final Intake intake;
    private final HardwareMap hardwareMap;
    private final FtcDashboard dashboard = FtcDashboard.getInstance();

    ShapingRig(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
        ShapingFiles.prepare();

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

    /** Runs the feeder with the back intake, and optionally the front one. Power 0 stops all three. */
    void setFeed(double feederPower, boolean frontIntake) {
        feederMotor.setPower(feederPower);
        intake.setIntakeFrontState(feederPower != 0 && frontIntake);
        intake.setIntakeBackState(feederPower != 0);
        intake.updateIntake();
    }

    int updateBallCount() {
        intake.updateIntake();
        return intake.getBallCount();
    }

    void stop() {
        setFeed(0, false);
        setShooterPower(0);
    }

    double getBatteryVoltage() {
        return hardwareMap.voltageSensor.iterator().next().getVoltage();
    }

    /**
     * Draws a chart on the Dashboard Field view, where it stays until redrawn.
     * @param runs Drawn in grey
     * @param main Drawn in blue
     * @param mainName What to call it in the legend
     * @param baseline Drawn in orange for comparison, or null
     */
    void drawChart(List<ShooterRun> runs, ShooterRun main, String mainName, ShooterRun baseline) {
        TelemetryPacket packet = new TelemetryPacket(false);
        RunChart.draw(packet.fieldOverlay(), runs, main, mainName, baseline);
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
