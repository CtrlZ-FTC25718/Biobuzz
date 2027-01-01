package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Only drives from the south east corner to the parking spot in the blue loading zone. Does not turn, shoot or collect.
 * Before init, place the robot in that corner facing east (0 degrees), with its front against the east wall, its right side
 * against the south wall, the flower intake up and the turret facing the back of the robot (180 degrees).
 * During init, set the seconds to wait before driving with the dpad of gamepad 1.
 */
@Autonomous(name = "Blue Park", group = "Auto")
public class BluePark extends AutoOpMode {
    // The odometry center is 10 in behind the front and 8 in from the side. The other 0.5 in are as in the other autos.
    private static final Pose START = POSES.of(133.5, 8.5, 0);
    private static final Pose PARK = POSES.of(130, 28, 0); // The same spot as in BlueNorthAuto, with the front 4 in off the wall
    private static final Path TO_PARK = line(START, PARK).constant(START);

    private static final double MAX_WAIT_SECONDS = 26; // Leaves time to park before the end of the auto

    private double waitSeconds = 0; // Starts at 0 at every init
    private boolean driving = false;

    @Override
    public void init() {
        createRobot(START, "Blue", 0, false);
        robot.setTracking(false); // The turret stays at the back
    }

    @Override
    public void init_loop() {
        setWaitTime();

        telemetry.addData("WAIT BEFORE PARKING", "%.1f s", waitSeconds);
        telemetry.addLine("Gamepad 1 dpad: up/down 1 s, right/left 0.5 s");
        super.init_loop();
    }

    private void setWaitTime() {
        if (gamepad1.dpadUpWasPressed()) waitSeconds += 1;
        if (gamepad1.dpadDownWasPressed()) waitSeconds -= 1;
        if (gamepad1.dpadRightWasPressed()) waitSeconds += 0.5;
        if (gamepad1.dpadLeftWasPressed()) waitSeconds -= 0.5;
        waitSeconds = Math.max(0, Math.min(MAX_WAIT_SECONDS, waitSeconds));
    }

    @Override
    public void start() {
        super.start();
        robot.flowerUp(); // It would hit the east wall when down
        robot.end(); // Nothing is shot, so the wheel stays off
        robot.logEvent("WAIT");
    }

    @Override
    public void loop() {
        if (!driving && autoTimer.seconds() >= waitSeconds) {
            driving = true;
            follower.follow(TO_PARK);
            robot.logEvent("PARK");
        }
        robot.update();

        if (driving) telemetry.addData("Parked", !follower.following());
        else telemetry.addData("Driving in", "%.1f s", waitSeconds - autoTimer.seconds());
        telemetry.addData("Pose", follower.pose());
        telemetry.update();
    }
}
