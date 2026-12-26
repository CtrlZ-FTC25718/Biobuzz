package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.io.IOException;

public class Robot {

    private final HardwareMap hardwareMap;

    // Subsystems
    // Package-Protected Visibility for the following fields
    final Intake intake;
    final Shooter shooter;
    final GameStatus situation;
    final Follower follower;
    final VoltageSensor sparky;

    // State Variables
    private GameState gameState;
    private boolean feedBlock = false;
    private int ballState = 0;
    private double bias = 0;

    // Geometric Variables
    private static final double[] redSouthPos = new double[]{60, 56};
    private static final double[] redNorthPos = new double[]{60, 88};
    private static final double[] blueSouthPos = new double[]{84, 56};
    private static final double[] blueNorthPos = new double[]{84, 88};

    // Game Constants
    private final String color;
    private static final double nominalShootVel = 1400;
    private static final double shotDuration = 4.0;
    private final double startAngle;
    private final double timeout = 2.0;

    public Robot(HardwareMap hardwareMap, Telemetry telemetry, Follower follower, String color, double turretStartAngle, int ballCount, boolean isAuto) {
        this.hardwareMap = hardwareMap;
        this.follower = follower;
        this.color = color;
        this.intake = new Intake(hardwareMap);
        this.sparky = hardwareMap.get(VoltageSensor.class, "PenguinHub2");
        try {
            shooter = new Shooter(hardwareMap, telemetry, follower, turretStartAngle, nominalShootVel, isAuto);
        } catch (IOException e) {
            throw new RuntimeException(e.getMessage());
        }
        this.situation = new GameStatus(hardwareMap, color);
        this.ballState = ballCount;
        this.startAngle = turretStartAngle;
        this.update();
        if (isAuto) {
            shooter.setAutoTimeout(timeout);
        }
    }

    // "Front End"
    public void shoot(String mode) {

        shooter.startFire(ballState, bias, shotDuration);

    }

    public void preShoot() {

        shooter.setShooterVelocity(nominalShootVel);

    }

    public void intake() {
        this.intake.setIntakeOn(true);
        this.shooter.setFeederPower(0.2);// Low power to feed ball in the slot
    }

    private void computeBias() {
        Pose pose = follower.pose();
        double[] target = shooter.getTarget();
        double dx = target[0] - pose.x();
        double dy = target[1] - pose.y();
        double distance = Math.sqrt(dx * dx + dy * dy);
        double rel_angle = Math.abs(this.startAngle - shooter.getState());
        double voltage = sparky.getVoltage();

        // Apply Formula:

        bias = 0.0;
    }

    // "Back End"

    public void update() {
        gameState = situation.update();
        ballState = intake.getBallCount();
        if(gameState == null) {
            shooter.setMode("Hold");
            shooter.setHold(180);
        } else {
            shooter.setMode("Track");
            if (color.equals("Red")) {
                double[] target = (gameState == GameState.RED_SOUTH) ? redSouthPos : redNorthPos;
                shooter.setTarget(target);
            } else {
                double[] target = (gameState == GameState.BLUE_SOUTH) ? blueSouthPos : blueNorthPos;
                shooter.setTarget(target);
            }
        }

        if (intake.getIntakeBackState() && intake.isBall1InSlot() && !feedBlock){
            shooter.setFeederPower(0);
            feedBlock = true;

        } else if (shooter.hasRecentlyFired()) {
            feedBlock = false;
        }
        
        shooter.updateShooter();
        intake.updateIntake();
        follower.update();
        computeBias();
    }

}