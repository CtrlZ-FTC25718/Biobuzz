package org.firstinspires.ftc.teamcode.test;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.firstinspires.ftc.teamcode.pedro.Constants;


/** Shows the four ball sensors while driving. */
@TeleOp(name = "Test BreakBeam TeleOp")
public class TestBreakBeamSensor extends OpMode {
    private Follower follower;
    private final DigitalChannel[] beams = new DigitalChannel[4];

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, Math.toRadians(90)));
        for (int i = 0; i < beams.length; i++) {
            beams[i] = hardwareMap.get(DigitalChannel.class, "breakBeam" + (i + 1));
            beams[i].setMode(DigitalChannel.Mode.INPUT);
        }
    }

    @Override
    public void init_loop() {
        follower.update();
    }

    @Override
    public void loop() {
        follower.manual(-gamepad1.right_stick_y * 0.8, -gamepad1.right_stick_x * 0.8, -gamepad1.left_stick_x * 0.9);
        for (int i = 0; i < beams.length; i++) {
            boolean clear = beams[i].getState();
            telemetry.addData("Bream Beam " + (i + 1) + " State Value = ", clear);
            telemetry.addData("Break Beam " + (i + 1), clear ? "NOT BROKEN" : "BROKEN (Object Detected)");
        }
        follower.update();
        telemetry.update();
    }
}
