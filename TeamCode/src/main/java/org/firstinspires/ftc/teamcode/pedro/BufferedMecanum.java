package org.firstinspires.ftc.teamcode.pedro;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.battery.BatteryBuffer;

import java.util.function.UnaryOperator;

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
    private UnaryOperator<DrivePowers> guard = powers -> powers;
    private boolean guarded = false; // In the present drive()

    /** @param config Motor names and directions, from {@link Constants} */
    public BufferedMecanum(HardwareMap map, MecanumConfig config) {
        super(map, config);
        this.battery = new BatteryBuffer(map);
    }

    /** Slows down path following. 1 is normal. */
    public void setAutoSpeed(double speed) {
        this.autoSpeed = speed;
    }

    /** Changes the powers while following or holding, after the limits. For keeping the robot off the hive. */
    public void setGuard(UnaryOperator<DrivePowers> guard) {
        this.guard = guard;
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        limit = manual ? 1 : MAX_AUTO_POWER * autoSpeed;
        turnLimit = manual ? 1 : MAX_AUTO_TURN;
        guarded = !manual;
        super.drive(powers, manual);
    }

    @Override
    public void applyDrive(DrivePowers powers) {
        double largest = 0;
        for (double power : computeWheelPowersUnnormalized(powers)) {
            largest = Math.max(largest, Math.abs(power));
        }
        double scale = largest > limit ? limit / largest : 1;
        double turn = Range.clip(powers.turn() * scale, -turnLimit, turnLimit);
        DrivePowers limited = new DrivePowers(powers.forward() * scale, powers.strafe() * scale, turn);
        if (guarded) limited = guard.apply(limited);
        double batteryScale = battery.getScale(1);
        super.applyDrive(new DrivePowers(limited.forward() * batteryScale, limited.strafe() * batteryScale, limited.turn() * batteryScale));
    }
}
