
package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.IOException;

@TeleOp(name = "Shooter Power")
public class ShooterPowerTesting extends OpMode {
    private Follower follower;
    private static final PoseFactory poseFactory = PoseFactory.degrees();
    private static final Pose startPose = poseFactory.of(0, 0, -90);
    private static final FtcDashboard dash = FtcDashboard.getInstance();

    private Intake intake;
    private Shooter shooter;

    private double currentTurretAngle = 0;
    private double targetVelocity = 0;

    private boolean feedBlock = false;

    public void init() {

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        intake = new Intake(hardwareMap);
        try {
            shooter = new Shooter(hardwareMap, telemetry, follower, 0.0, 1400, false);
        } catch (IOException e) {
            throw new RuntimeException(e.getMessage());
        }
        double[] target = new double[]{-32 , 44};
        shooter.setTarget(target);
        shooter.setMode("Track");
        shooter.setHold(0);

        //Turret.KP = 0.875; // KU - .475; TU - .38

//        turret = new Turret(hardwareMap, telemetry, follower);
//
//        turret.setTarget(TARGET);
//        turret.setMode("Track");

//        telemetry.addLine("Turret Tracking Initialized");
//        telemetry.addData("Target X", TARGET[0]);
//        telemetry.addData("Target Y", TARGET[1]);
//        telemetry.update();
    }

    @Override
    public void init_loop() {
        follower.update();

    }

    @Override
    public void start() {
    }

    @Override
    public void loop() {
        // Robot movement
        follower.manual(
                -gamepad1.right_stick_y * 0.8,
                -gamepad1.right_stick_x * 0.8,
                -gamepad1.left_stick_x * 0.9
        );

        // Update localization
        follower.update();

        // Update turret tracking
        shooter.track();

        // Telemetry
//        telemetry.addData("Target X", TARGET[0]);
//        telemetry.addData("Target Y", TARGET[1]);
//        telemetry.addData("shooter State", shooter.getState());
//
//        telemetry.update();

        if (gamepad1.a) {
//            this.shooter.setHold(0);
//            this.shooter.setMode("Hold");
            this.intake.setIntakeOn(true);
            this.shooter.setFeederPower(0.2);// Low power to feed ball in the slot

        }
        else if (gamepad1.b) {
            this.intake.setIntakeOn(false);
            this.shooter.setFeederPower((0.0)); // Low power to feed ball in the slot
        }
        else if (gamepad1.x) {
            this.shooter.startFire(this.intake.getBallCount(), targetVelocity, 4);
        }
        else if (gamepad1.y) {
            this.shooter.turnShooterOff();
        }
        else if (gamepad1.right_trigger_pressed) {
            this.shooter.setFeederPower(1.0);
        }
        else if (gamepad1.left_trigger_pressed) {
            this.shooter.setFeederPower(0);
        }
//        else if (gamepad1.leftBumperWasPressed()){
//            this.shooter.setFeederPower(-0.8);
//        }
        else if (gamepad1.dpad_left) {shooter.setHold(--currentTurretAngle);}
        else if (gamepad1.dpad_right) {shooter.setHold(++currentTurretAngle);}
        else if(gamepad1.leftBumperWasPressed()){
            targetVelocity -=10;
        }
        else if(gamepad1.rightBumperWasPressed()){
            targetVelocity +=10;
        }

//        else{
//            shooter.setHold(0.0);
//        }

        /*if(gamepad1.rightTriggerWasPressed()){
            shooter.KP += 0.01;
        } else if (gamepad1.leftTriggerWasPressed()){
            shooter.KP -= 0.01;
        } else if (gamepad1.rightBumperWasPressed()) {
            shooter.KP += .001;
        } else if (gamepad1.leftBumperWasPressed()) {
            shooter.KP -= .001;
        }*/
        shooter.updateShooter();
        intake.updateIntake();
        if (intake.getIntakeBackState() && intake.isBall1InSlot() && !feedBlock){
            shooter.setFeederPower(0);
            feedBlock = true;

        } else if (shooter.hasRecentlyFired()) {
            feedBlock = false;
        }
//        this.shooter.moveTurretToAngle(turretAngle);

        telemetry.addData("Battery Voltage", shooter.getVoltage());
        telemetry.addData("Shooter Bias", targetVelocity);
        telemetry.addData("Relative shooter Angle", shooter.getState());
        telemetry.addData("Shooter Angular Velocity", shooter.getShooterVelocity());
        intake.testSensors(telemetry);
        telemetry.addData("Ball Count", intake.getBallCount());
        telemetry.addData("Intake Full", intake.isIntakeFull());
        //telemetry.addData("KF", "%.4f",shooter.KP);
        telemetry.update();
        TelemetryPacket packet = new TelemetryPacket(false);
        packet.put("Shooter Velocity State", shooter.getShooterVelocity());
        dash.sendTelemetryPacket(packet);
    }

    @Override
    public void stop() {
    }

}

