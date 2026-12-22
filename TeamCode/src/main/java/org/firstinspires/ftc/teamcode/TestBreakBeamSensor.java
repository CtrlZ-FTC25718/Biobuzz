
package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Test BreakBeam TeleOp")
public class TestBreakBeamSensor extends OpMode {
    private Follower follower;
    private static final PoseFactory poseFactory = PoseFactory.degrees();
    private static final Pose startPose = poseFactory.of(0, 0, 90);

    private DigitalChannel breakBeam1;
    public void init() {

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        breakBeam1 = hardwareMap.get(DigitalChannel.class, "breakBeam1");
        breakBeam1.setMode(DigitalChannel.Mode.INPUT);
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

        boolean isBeamClear = breakBeam1.getState();
        telemetry.addData("Bream Beam 1 State Value = ", isBeamClear);
        if (!isBeamClear) {
            telemetry.addData("Break Beam 1", "BROKEN (Object Detected)");
        } else {
            telemetry.addData("Break Beam 1", "NOT BROKEN");
        }
        // Update localization
        follower.update();
        telemetry.update();
    }

    @Override
    public void stop() {
    }

}
