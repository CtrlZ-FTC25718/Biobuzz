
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

    private DigitalChannel breakBeam1, breakBeam2, breakBeam3, breakBeam4;
    public void init() {

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        breakBeam1 = hardwareMap.get(DigitalChannel.class, "breakBeam1");
        breakBeam1.setMode(DigitalChannel.Mode.INPUT);

        breakBeam2 = hardwareMap.get(DigitalChannel.class, "breakBeam2");
        breakBeam2.setMode(DigitalChannel.Mode.INPUT);

        breakBeam3 = hardwareMap.get(DigitalChannel.class, "breakBeam3");
        breakBeam3.setMode(DigitalChannel.Mode.INPUT);

        breakBeam4 = hardwareMap.get(DigitalChannel.class, "breakBeam4");
        breakBeam4.setMode(DigitalChannel.Mode.INPUT);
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

        boolean isBeamClear1 = breakBeam1.getState();
        telemetry.addData("Bream Beam 1 State Value = ", isBeamClear1);
        if (!isBeamClear1) {
            telemetry.addData("Break Beam 1", "BROKEN (Object Detected)");
        } else {
            telemetry.addData("Break Beam 1", "NOT BROKEN");
        }

        boolean isBeamClear2 = breakBeam2.getState();
        telemetry.addData("Bream Beam 2 State Value = ", isBeamClear2);
        if (!isBeamClear2) {
            telemetry.addData("Break Beam 2", "BROKEN (Object Detected)");
        } else {
            telemetry.addData("Break Beam 2", "NOT BROKEN");
        }

        boolean isBeamClear3 = breakBeam3.getState();
        telemetry.addData("Bream Beam 3 State Value = ", isBeamClear3);
        if (!isBeamClear3) {
            telemetry.addData("Break Beam 3", "BROKEN (Object Detected)");
        } else {
            telemetry.addData("Break Beam 3", "NOT BROKEN");
        }

        boolean isBeamClear4 = breakBeam4.getState();
        telemetry.addData("Bream Beam 4 State Value = ", isBeamClear4);
        if (!isBeamClear4) {
            telemetry.addData("Break Beam 4", "BROKEN (Object Detected)");
        } else {
            telemetry.addData("Break Beam 4", "NOT BROKEN");
        }
        // Update localization
        follower.update();
        telemetry.update();
    }

    @Override
    public void stop() {
    }

}
