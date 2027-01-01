package org.firstinspires.ftc.teamcode.battery;

import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Robot;

/**
 * Connects the robot to {@link BatteryModel}, which predicts the voltage, {@link BatteryBuffer}, which corrects powers with that, and
 * {@link BatteryLog}. In every loop: read(), follower.update(), writeLog(), and then predict() once the new drive powers are set.
 */
public class BatteryMonitor {
    private static final String[] DRIVE_MOTORS = {"leftFront", "rightFront", "leftRear", "rightRear"}; // As in BatteryModel.getLoads()

    private final Robot robot;
    private final DcMotorEx[] driveMotors = new DcMotorEx[DRIVE_MOTORS.length];
    private final DcMotorEx feederMotor, intakeFrontMotor, intakeBackMotor;
    private final VoltageSensor voltageSensor;
    private final BatteryModel model;
    private final BatteryLog log; // Null when it is turned off
    private final ElapsedTime readTimer = new ElapsedTime(); // Time since the last read()
    private double expectedVoltage = Double.NaN; // By the model, before it saw the reading
    private String task;

    /** @param robot Needs all its parts already */
    public BatteryMonitor(HardwareMap hardwareMap, Robot robot, String task) {
        this.robot = robot;
        this.task = task;
        log = BatteryLog.ENABLED ? new BatteryLog(hardwareMap) : null;
        if (log != null) log.sample(robot.shooter); // The battery at rest
        for (int i = 0; i < DRIVE_MOTORS.length; i++) driveMotors[i] = hardwareMap.get(DcMotorEx.class, DRIVE_MOTORS[i]);
        feederMotor = hardwareMap.get(DcMotorEx.class, "feederMotor");
        intakeFrontMotor = hardwareMap.get(DcMotorEx.class, "intakeMotorFront");
        intakeBackMotor = hardwareMap.get(DcMotorEx.class, "intakeMotorBack");
        voltageSensor = hardwareMap.get(VoltageSensor.class, "PenguinHub2");
        model = new BatteryModel(voltageSensor.getVoltage());
        writeLog();
    }

    /** Names what the robot does now, for the log. */
    public void setTask(String task) {
        this.task = task;
    }

    /** Reads the voltage and compares it with the model under the commands of the last loop. Call before any new command. */
    public void read() {
        if (log != null) log.sample(robot.shooter);
        double voltage = log != null ? log.getVoltage() : voltageSensor.getVoltage();
        double[] loads = getLoads();
        expectedVoltage = model.predict(loads);
        model.updateBase(voltage, loads, readTimer.seconds());
        readTimer.reset();
        BatteryBuffer.setPrediction(model.predict(loads));
    }

    /** Predicts again with the present motor powers, before the voltage shows them. */
    public void predict() {
        BatteryBuffer.setPrediction(model.predict(getLoads()));
    }

    /** What the motors do right now. The powers are the last ones sent, which the SDK remembers. */
    private double[] getLoads() {
        double[] drive = new double[driveMotors.length];
        for (int i = 0; i < drive.length; i++) drive[i] = driveMotors[i].getPower();
        Velocity speed = robot.follower.velocity();
        double heading = robot.follower.pose().heading();
        double cos = Math.cos(heading), sin = Math.sin(heading);
        double forward = speed.vx * cos + speed.vy * sin, left = speed.vy * cos - speed.vx * sin;
        return BatteryModel.getLoads(drive, forward, left, speed.omega,
                robot.shooter.getWheelPower(), robot.shooter.getLastVelocity(),
                feederMotor.getPower(), intakeFrontMotor.getPower(), intakeBackMotor.getPower(), robot.shooter.getCommand());
    }

    /** Writes the row of the last read(). */
    public void writeLog() {
        if (log == null) return;
        log.write(robot.follower.velocity(), robot.follower.pose().heading(), robot.shooter.getState(), robot.flowerIntake.getPosition(),
                robot.intake.getBallCount(), robot.isShooting(), robot.shooter.isFeeding(), task, expectedVoltage, model.getBase());
    }

    /** Closes the log. Call once at the end of the run. */
    public void close() {
        if (log != null) log.close();
    }
}
