package org.firstinspires.ftc.teamcode.pedro;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.BatteryBuffer;

/** Mecanum drive that behaves the same on a full battery, with a power limit while following paths. */
@Config
public class BufferedMecanum extends Mecanum {
    /** Largest wheel power while following or holding, at the nominal voltage. Lower is smoother but slower. */
    public static double MAX_AUTO_POWER = 0.85;
    /** The same for turning only. More makes the robot swing around its target heading when the loop is slow. */
    public static double MAX_AUTO_TURN = 0.5;

    private final BatteryBuffer battery;
    private double limit = 1;
    private double turnLimit = 1;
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
        this.turnLimit = manual ? 1 : MAX_AUTO_TURN;
        super.drive(powers, manual);
    }

    @Override
    public void applyDrive(DrivePowers powers) {
        double largest = 0;
        for (double power : this.computeWheelPowersUnnormalized(powers)) {
            largest = Math.max(largest, Math.abs(power));
        }
        double scale = largest > this.limit ? this.limit / largest : 1;
        double turn = Range.clip(powers.turn() * scale, -this.turnLimit, this.turnLimit);
        double battery = this.battery.getScale(1);
        super.applyDrive(new DrivePowers(powers.forward() * scale * battery, powers.strafe() * scale * battery, turn * battery));
    }
}
