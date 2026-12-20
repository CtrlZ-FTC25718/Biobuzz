
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.pedropathing.follower.Follower;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Turret Target Tracking")
public class SimpleOpMode extends OpMode {

    private Follower follower;
    private Turret turret;

    private static final PoseFactory poseFactory = PoseFactory.degrees();
    private static final Pose startPose = poseFactory.of(0, 0, 90);

    private static final double[] TARGET = {-50, 80};

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        turret = new Turret(hardwareMap, telemetry, follower,0.0);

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
    public void start() {
    }

    @Override
    public void loop() {

        // Robot movement
        follower.manual(
                -gamepad1.left_stick_y * 0.5,
                gamepad1.left_stick_x * 0.5,
                gamepad1.right_stick_x * 0.5
        );

        // Update localization
        follower.update();

        // Update turret tracking
        turret.track();

        // Telemetry
        telemetry.addData("Target X", TARGET[0]);
        telemetry.addData("Target Y", TARGET[1]);
        telemetry.addData("Turret State", turret.getState());

        telemetry.update();

        if (gamepad1.a) {
            this.turret.setHold(0);
            this.turret.setMode("Hold");
        } else if (gamepad1.b) {
            this.turret.setHold(Math.PI / 4);
        } else if (gamepad1.x) {
            this.turret.setHold(Math.PI);
        } else if (gamepad1.y) {
            this.turret.setHold(Math.PI / 2);
        } else if (gamepad1.right_trigger_pressed) {
            this.turret.setHold(Math.PI * 1.5);
        } else if (gamepad1.left_trigger_pressed) {
            this.turret.setHold(Math.PI * .75);
        }
    }

    @Override
    public void stop() {
        turret.setCommand(0.0);
    }
}
