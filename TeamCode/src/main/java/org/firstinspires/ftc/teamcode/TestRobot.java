
package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Test Robot TeleOp")
public class TestRobot extends OpMode {
    private Follower follower;
    private static final PoseFactory poseFactory = PoseFactory.degrees();
    private static final Pose startPose = poseFactory.of(0, 0, 90);

    private Intake intake;
    private Shooter shooter;
    private Turret turret;
    private FlowerIntake flower;


    private double turretAngle = 0.0;

    public void init() {

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap, telemetry, follower, 180, 1412.5, false);
        //shooter = new Shooter(hardwareMap, telemetry, follower, 0.0);
        double[] target = new double[]{-30.0,-24.0};
        flower = new FlowerIntake(hardwareMap);
        shooter.setTarget(target);
        shooter.setMode("Track");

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
//        telemetry.addData("Turret State", turret.getState());
//
//        telemetry.update();

        if (gamepad1.a) {
//            this.turret.setHold(0);
//            this.turret.setMode("Hold");
            this.intake.setIntakeOn(true);
            this.shooter.setFeederPower(0.35);// Low power to feed ball in the slot

        }
        else if (gamepad1.b) {
            this.intake.setIntakeOn(false);
            this.shooter.setFeederPower((0.0)); // Low power to feed ball in the slot
        }
        else if (gamepad1.x) {
            this.shooter.turnShooterOn("High");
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
        else if (gamepad1.leftBumperWasPressed()){

            this.shooter.setFeederPower(-0.8);
        }
        if (gamepad1.dpad_left) {
//            turret.setHold(90);
            flower.flowerUp();

        }
        else if (gamepad1.dpad_right) {
//            turret.setHold(270);
            flower.flowerDown();
        }

        if (gamepad1.dpad_up) {
            shooter.setShooterVelocity(shooter.getShooterVelocity() + 50);
        }
        else if (gamepad1.dpad_down) {
            shooter.setShooterVelocity(shooter.getShooterVelocity() - 50);
        }

//        else{
//            turret.setHold(0.0);
//        }

        /*if(gamepad1.rightTriggerWasPressed()){
            Turret.KP += 0.01;
        } else if (gamepad1.leftTriggerWasPressed()){
            Turret.KP -= 0.01;
        } else if (gamepad1.rightBumperWasPressed()) {
            Turret.KP += .001;
        } else if (gamepad1.leftBumperWasPressed()) {
            Turret.KP -= .001;
        }*/

        shooter.updateShooter();
        intake.updateIntake();
//        this.turret.moveTurretToAngle(turretAngle);

        intake.testSensors(telemetry);
        telemetry.addData("Ball Count", intake.getBallCount());
        telemetry.addData("Intake Full", intake.isIntakeFull());

        telemetry.addData("Turret Tics (Raw)", shooter.getEncoderPosTicsRaw());
        telemetry.addData("Turret Tics (After Gear Ratio)", shooter.getEncoderPosTics());
        telemetry.addData("Turret Angle (Rad)", "%.2f", shooter.getUnbiasedPosRad());
        //telemetry.addData("KF", "%.4f",Turret.KP);
        telemetry.addData("ShooterVelocity: ", shooter.getShooterVelocity());
        telemetry.update();
    }

    @Override
    public void stop() {
    }

}
