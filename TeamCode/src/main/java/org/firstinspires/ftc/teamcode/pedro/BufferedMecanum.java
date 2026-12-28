package org.firstinspires.ftc.teamcode.pedro;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.BatteryBuffer;

/** Mecanum drive that behaves the same on a full battery, with a power limit while following paths. */
@Config
public class BufferedMecanum extends Mecanum {
    /** Largest wheel power while following or holding, at the nominal voltage. Lower is smoother but slower. */
    public static double MAX_AUTO_POWER = 0.7;

    private final BatteryBuffer battery;
    private double limit = 1;
    private double autoSpeed = 1;

    public BufferedMecanum(HardwareMap map, MecanumConfig config) {
        super(map, config);
        this.battery = new BatteryBuffer(map);
    }

    /** Slows down path following. 1 is normal. */
    public void setAutoSpeed(double speed) {
        this.autoSpeed = speed;
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        this.limit = manual ? 1 : MAX_AUTO_POWER * this.autoSpeed;
        super.drive(powers, manual);
    }

    @Override
    public void applyDrive(DrivePowers powers) {
        double largest = 0;
        for (double power : this.computeWheelPowersUnnormalized(powers)) {
            largest = Math.max(largest, Math.abs(power));
        }
        double scale = this.battery.getScale(1);
        if (largest > this.limit) {
            scale *= this.limit / largest;
        }
        super.applyDrive(new DrivePowers(powers.forward() * scale, powers.strafe() * scale, powers.turn() * scale));
    }
}
