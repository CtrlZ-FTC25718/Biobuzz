package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.firstinspires.ftc.teamcode.shooter.Turret;

/**
 * Tests the magnetic sensor of the turret. Point the turret to the back (180 degrees) before init, press start, and
 * slowly turn it by hand all the way past the magnet. The middle of where the sensor first and last saw the magnet is
 * the angle of the magnet. This OpMode never turns the turret.
 */
@TeleOp(name = "testTurretLimitSwitch")
public class TestTurretLimitSwitch extends OpMode {
    private static final double START_ANGLE = 180; // Degrees

    private DigitalChannel limitSwitch;
    private Turret turret;

    // Turret angles in degrees
    private double lastAngle = Double.NaN; // In the loop before
    private double firstSeen;
    private double midpoint, width;

    private boolean wasDetected = false;
    private double entryDirection; // 1 or -1, or 0 if unknown
    private int passes = 0;

    @Override
    public void init() {
        limitSwitch = hardwareMap.get(DigitalChannel.class, "turretLimitSwitch");
        limitSwitch.setMode(DigitalChannel.Mode.INPUT);
        turret = new Turret(hardwareMap, telemetry, null, START_ANGLE);
        telemetry.addLine("Turret must point to the back now. Press start, then turn it by hand");
        telemetry.update();
    }

    @Override
    public void loop() {
        boolean detected = !limitSwitch.getState(); // The state is false near a magnet
        turret.updateState();
        double angle = Math.toDegrees(turret.getState());

        if (detected && !wasDetected) enterMagnet(angle);
        if (!detected && wasDetected) leaveMagnet(angle);
        wasDetected = detected;
        lastAngle = angle;

        showResults(detected, angle);
    }

    private void enterMagnet(double angle) {
        firstSeen = angle;
        entryDirection = getDirection(angle);
    }

    /** Only counts if the turret went all the way past the magnet, and did not turn back. */
    private void leaveMagnet(double angle) {
        if (entryDirection == 0 || getDirection(angle) != entryDirection) return;
        double lastSeen = lastAngle;
        midpoint = (firstSeen + lastSeen) / 2;
        width = Math.abs(lastSeen - firstSeen);
        passes++;
    }

    private double getDirection(double angle) {
        return Double.isNaN(lastAngle) ? 0 : Math.signum(angle - lastAngle);
    }

    private void showResults(boolean detected, double angle) {
        telemetry.addLine(detected ? "TURRET AT CLIP ANGLE" : "No magnet");
        telemetry.addData("Turret angle", "%.1f", wrap(angle));
        telemetry.addData("Passes", passes);
        if (passes > 0) {
            telemetry.addData("Midpoint", "%.1f", wrap(midpoint));
            telemetry.addData("Detected over", "%.1f degrees", width);
        }
        telemetry.update();
    }

    /** The same direction from 0 to 360 degrees. */
    private static double wrap(double degrees) {
        return (degrees % 360 + 360) % 360;
    }
}
