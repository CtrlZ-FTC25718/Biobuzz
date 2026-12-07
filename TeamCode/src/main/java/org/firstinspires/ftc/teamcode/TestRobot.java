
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
    private shooter shooter;


    public void init() {

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        intake = new Intake(hardwareMap);

        shooter = new shooter(hardwareMap);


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
//        turret.track();

        // Telemetry
//        telemetry.addData("Target X", TARGET[0]);
//        telemetry.addData("Target Y", TARGET[1]);
//        telemetry.addData("Turret State", turret.getState());
//
//        telemetry.update();

        if (gamepad1.rightBumperWasPressed()) {
//            this.turret.setHold(0);
//            this.turret.setMode("Hold");
            this.intake.setIntakeOn(true);
        } else if (gamepad1.a) {
            this.intake.setIntakeOn(false);
        } else if (gamepad1.x) {
            this.shooter.setShooterPower(0.9);
        } else if (gamepad1.y) {
            this.shooter.setShooterPower(0);
        } else if (gamepad1.right_trigger_pressed) {
            this.shooter.setFeederPower(0.8);
        } else if (gamepad1.left_trigger_pressed) {
            this.shooter.setFeederPower(0);
        } else if (gamepad1.leftBumperWasPressed()){
            this.shooter.setFeederPower(-0.8);
        }

        this.shooter.updateShooter();
        this.intake.updateIntake();
    }

    @Override
    public void stop() {

    }

}
