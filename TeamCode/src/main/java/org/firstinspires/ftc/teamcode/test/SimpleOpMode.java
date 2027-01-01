package org.firstinspires.ftc.teamcode.test;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.shooter.Turret;


/** Tests turret tracking while driving. A: hold instead of tracking. The other buttons set the angle to hold. */
@TeleOp(name = "Turret Target Tracking")
public class SimpleOpMode extends OpMode {
    private static final double[] TARGET = {5, 35};

    private Follower follower;
    private Turret turret;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, Math.toRadians(-90)));
        turret = new Turret(hardwareMap, telemetry, follower, 0);
        turret.setTarget(TARGET);
        turret.setMode("Track");

        telemetry.addLine("Turret Tracking Initialized");
        telemetry.addData("Target X", TARGET[0]);
        telemetry.addData("Target Y", TARGET[1]);
        telemetry.update();
    }

    @Override
    public void init_loop() {
        follower.update();
        turret.setStartPosition(0);
    }

    @Override
    public void loop() {
        follower.manual(-gamepad1.left_stick_y * 0.5, gamepad1.left_stick_x * 0.5, gamepad1.right_stick_x * 0.5);
        follower.update();
        turret.track();

        telemetry.addData("Target X", TARGET[0]);
        telemetry.addData("Target Y", TARGET[1]);
        telemetry.addData("Turret State", turret.getState());
        telemetry.update();

        updateHold();
    }

    private void updateHold() {
        if (gamepad1.a) {
            turret.setHold(0);
            turret.setMode("Hold");
        } else if (gamepad1.b) { // These are radians, but setHold() takes degrees, so all of them hold at about 0
            turret.setHold(Math.PI / 4);
        } else if (gamepad1.x) {
            turret.setHold(Math.PI);
        } else if (gamepad1.y) {
            turret.setHold(Math.PI / 2);
        } else if (gamepad1.right_trigger_pressed) {
            turret.setHold(Math.PI * 1.5);
        } else if (gamepad1.left_trigger_pressed) {
            turret.setHold(Math.PI * .75);
        }
    }

    @Override
    public void stop() {
        turret.setCommand(0.0);
    }
}
