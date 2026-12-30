package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Only drives from the south east corner to the parking spot in the blue loading zone. Does not turn, shoot or collect.
 * Before init, place the robot in that corner facing east (0 degrees), with its front against the east wall, its right side
 * against the south wall, the flower intake up and the turret facing the back of the robot (180 degrees).
 * During init, set the seconds to wait before driving with the dpad of gamepad 1: up and down for 1 s, right and left for 0.5 s.
 */
@Autonomous(name = "Blue Park", group = "Auto")
public class BluePark extends OpMode {
    private static final PoseFactory POSES = PoseFactory.degrees();
    // The odometry center is 10 in behind the front and 8 in from the side. The other 0.5 in are as in the other autos.
    private static final Pose START = POSES.of(133.5, 8.5, 0);
    private static final Pose PARK = POSES.of(130, 28, 0); // The same spot as in BlueNorthAuto, with the front 4 in off the wall
    private static final Path TO_PARK = line(START, PARK).constant(START);

    private static final double MAX_WAIT_SECONDS = 26; // Leaves time to park before the end of the auto

    private Follower follower;
    private Robot robot;
    private double waitSeconds = 0; // Starts at 0 at every init
    private boolean driving = false;
    private final ElapsedTime timer = new ElapsedTime(); // Time since the start

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(START);
        robot = new Robot(hardwareMap, telemetry, follower, "Blue", 180, 0, true);
        robot.setTracking(false); // The turret stays at the back
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpadUpWasPressed()) waitSeconds += 1;
        if (gamepad1.dpadDownWasPressed()) waitSeconds -= 1;
        if (gamepad1.dpadRightWasPressed()) waitSeconds += 0.5;
        if (gamepad1.dpadLeftWasPressed()) waitSeconds -= 0.5;
        waitSeconds = Math.max(0, Math.min(MAX_WAIT_SECONDS, waitSeconds));

        telemetry.addData("WAIT BEFORE PARKING", "%.1f s", waitSeconds);
        telemetry.addLine("Gamepad 1 dpad: up/down 1 s, right/left 0.5 s");
        telemetry.update();
    }

    @Override
    public void start() {
        timer.reset();
        robot.flowerUp(); // It would hit the east wall when down
        robot.end(); // Nothing is shot, so the wheel stays off
        robot.logEvent("WAIT");
    }

    @Override
    public void loop() {
        if (!driving && timer.seconds() >= waitSeconds) {
            driving = true;
            follower.follow(TO_PARK);
            robot.logEvent("PARK");
        }
        robot.update();

        if (driving) telemetry.addData("Parked", !follower.following());
        else telemetry.addData("Driving in", "%.1f s", waitSeconds - timer.seconds());
        telemetry.addData("Pose", follower.pose());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (robot == null) return;
        robot.end();
        robot.close();
    }
}
