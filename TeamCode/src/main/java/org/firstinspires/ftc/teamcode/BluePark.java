package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Only drives from the south east corner to the parking spot in the blue loading zone. Does not turn, shoot or collect.
 * Before init, place the robot in that corner facing east (0 degrees), with its front against the east wall, its right side
 * against the south wall, the flower intake up and the turret facing the back of the robot (180 degrees).
 */
@Autonomous(name = "Blue Park", group = "Auto")
public class BluePark extends OpMode {
    private static final PoseFactory POSES = PoseFactory.degrees();
    // The odometry center is 10 in behind the front and 8 in from the side. The other 0.5 in are as in the other autos.
    private static final Pose START = POSES.of(133.5, 8.5, 0);
    private static final Pose PARK = POSES.of(130, 28, 0); // The same spot as in BlueNorthAuto, with the front 4 in off the wall
    private static final Path TO_PARK = line(START, PARK).constant(START);

    private Follower follower;
    private Robot robot;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(START);
        robot = new Robot(hardwareMap, telemetry, follower, "Blue", 180, 0, true);
        robot.setTracking(false); // The turret stays at the back
    }

    @Override
    public void start() {
        robot.flowerUp(); // It would hit the east wall when down
        robot.end(); // Nothing is shot, so the wheel stays off
        follower.follow(TO_PARK);
        robot.logEvent("PARK");
    }

    @Override
    public void loop() {
        robot.update();

        telemetry.addData("Parked", !follower.following());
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
