package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Records battery voltage, currents, motors and servos in FIRST/data/BatteryLog-(date).csv, one row per loop, to fit a
 * battery model. sample() reads everything before the loop sends new commands, so each row has the commands that caused
 * its voltage. The powers are what the motors really got, so already corrected by BatteryBuffer.
 */
@Config
public class BatteryLog {
    /** Takes effect at the next init. Every loop takes longer while this is on, by the readMs column. */
    public static boolean ENABLED = true;
    /**
     * How many of the 8 motor currents to read in each loop, taking turns. The others stay empty in that row. Each one
     * takes extra time. The voltage and the total currents are read in every loop.
     */
    public static int CURRENTS_PER_LOOP = 2;

    private static final String[] MOTORS = {"leftFront", "rightFront", "leftRear", "rightRear", "shooterMotor",
            "feederMotor", "intakeMotorFront", "intakeMotorBack"};
    private static final int RIGHT_REAR = 3, SHOOTER = 4;

    private final RunLog log;
    private final VoltageSensor voltageSensor;
    private final List<LynxModule> hubs;
    private final DcMotorEx[] motors = new DcMotorEx[MOTORS.length];

    private int nextCurrent = 0;
    private String measured = "";
    private double voltage = Double.NaN;

    public BatteryLog(HardwareMap hardwareMap) {
        voltageSensor = hardwareMap.get(VoltageSensor.class, "PenguinHub2");
        hubs = new ArrayList<>(hardwareMap.getAll(LynxModule.class));
        StringBuilder header = new StringBuilder("sampleTime,readMs,volts");
        for (LynxModule hub : hubs) {
            String name = hardwareMap.getNamesOf(hub).toString().replaceAll("[^A-Za-z0-9]+", "");
            header.append(",hubAmps_").append(name.isEmpty() ? "" + hub.getModuleAddress() : name);
        }
        for (int i = 0; i < MOTORS.length; i++) {
            motors[i] = hardwareMap.get(DcMotorEx.class, MOTORS[i]);
            // The wheel is velocity controlled, so its real power is not known. The turret encoder is in the rightRear port.
            header.append(i == SHOOTER ? ",target_" : ",power_").append(MOTORS[i]);
            header.append(i == RIGHT_REAR ? ",speed_turretEncoder" : ",speed_" + MOTORS[i]);
            header.append(",amps_").append(MOTORS[i]);
        }
        header.append(",shooterGainScale,turretPower,turretDeg,flowerPosition,forwardSpeed,leftSpeed,turnSpeed,balls,"
                + "shooting,feeding,task,modelVolts,modelBase");
        log = new RunLog("BatteryLog", header.toString());
    }

    /** Reads the hubs. Call before anything in the loop changes a motor. */
    public void sample(Shooter shooter) {
        double start = log.getSeconds();
        StringBuilder row = new StringBuilder();
        voltage = voltageSensor.getVoltage();
        add(row, voltage, 3); // Not smoothed. The currents follow right after it
        for (LynxModule hub : hubs) add(row, hub.getCurrent(CurrentUnit.AMPS), 3);

        double[] currents = new double[motors.length];
        Arrays.fill(currents, Double.NaN);
        for (int i = 0; i < Math.min(CURRENTS_PER_LOOP, motors.length); i++) {
            currents[nextCurrent] = motors[nextCurrent].getCurrent(CurrentUnit.AMPS);
            nextCurrent = (nextCurrent + 1) % motors.length;
        }

        // One read per hub gets the speeds of all its motors. Only here, so that the rest of the loop reads as before.
        List<LynxModule.BulkCachingMode> modes = new ArrayList<>();
        for (LynxModule hub : hubs) {
            modes.add(hub.getBulkCachingMode());
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            hub.clearBulkCache();
        }
        try {
            for (int i = 0; i < motors.length; i++) {
                add(row, i == SHOOTER ? shooter.getTargetVelocity() : motors[i].getPower(), 3);
                add(row, motors[i].getVelocity(), 0); // Ticks per second, 0 without an encoder cable
                add(row, currents[i], 3);
            }
        } finally {
            for (int i = 0; i < hubs.size(); i++) {
                hubs.get(i).clearBulkCache();
                hubs.get(i).setBulkCachingMode(modes.get(i));
            }
        }
        add(row, shooter.getGainScale(), 3);
        add(row, shooter.getCommand(), 3);
        measured = String.format(Locale.US, "%.4f,%.1f%s", start, (log.getSeconds() - start) * 1000, row);
    }

    /** In the last sample(). */
    public double getVoltage() {
        return voltage;
    }

    /**
     * Writes the row of the last sample(). Speeds of the robot are in inches and radians per second. The model columns are
     * what BatteryModel expected before it saw the voltage, and its voltage without load.
     */
    public void write(Velocity speed, double heading, double turret, double flowerPosition, int balls, boolean shooting,
                      boolean feeding, String task, double modelVolts, double modelBase) {
        StringBuilder row = new StringBuilder(measured);
        add(row, Math.toDegrees(turret), 1);
        add(row, flowerPosition, 2);
        add(row, speed.vx * Math.cos(heading) + speed.vy * Math.sin(heading), 1);
        add(row, speed.vy * Math.cos(heading) - speed.vx * Math.sin(heading), 1);
        add(row, speed.omega, 2);
        row.append(',').append(balls).append(',').append(shooting).append(',').append(feeding);
        row.append(',').append(task.replaceAll("[,\\r\\n]+", ";"));
        add(row, modelVolts, 3);
        add(row, modelBase, 3);
        log.write(row.toString());
    }

    public void close() {
        log.close();
    }

    private static void add(StringBuilder row, double value, int decimals) {
        row.append(',');
        if (Double.isFinite(value)) row.append(String.format(Locale.US, "%." + decimals + "f", value));
    }
}
