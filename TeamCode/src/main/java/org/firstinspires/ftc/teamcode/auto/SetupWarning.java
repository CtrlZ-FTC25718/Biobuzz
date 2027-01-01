package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.GameState;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.vision.TagLocalizer;

import java.util.EnumMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Looks for mistakes in the setup of an auto, between INIT and the start. While it finds any, all lights blink red and orange,
 * both gamepads rumble, and the telemetry tells what is wrong. Otherwise the lights show the balls. It never moves the robot.
 */
class SetupWarning {
    /** What can be wrong, and for how many seconds it must be so before it counts. */
    private enum Problem {
        HUB(1), CAMERA(1), NO_TAGS(3), PLACE(0), HIVE(0), ODOMETRY(1), MOVED(0.5), TURRET(0.5), TURRET_SWITCH(0.5), SWITCH_PLUG(0),
        BALLS(1), BATTERY(1);

        final double seconds;

        Problem(double seconds) {
            this.seconds = seconds;
        }
    }

    private static final double MAX_PLACE_ERROR = 8; // Inches. The camera was at most 4.6 in off in real runs
    private static final double MAX_ANGLE_ERROR = 10; // Degrees. Turrets were placed up to about 6 degrees wrong
    private static final double MAX_MOVED_INCHES = 2, MAX_MOVED_ANGLE = 5; // Since INIT, degrees also for the turret
    private static final double MIN_VOLTAGE = 12; // At rest. In the logs, 1 of 15 runs started lower

    private static final double CHECK_SECONDS = 4; // After INIT, until every problem would have shown

    private final Robot robot;
    private final Pose start;
    private final boolean isRed;
    private final int ballCount;
    private final boolean expectTags;

    private final List<LynxModule> hubs;
    private final GoBildaPinpointDriver pinpoint;
    private final VoltageSensor voltageSensor;
    private final TagLocalizer localizer = new TagLocalizer();
    private Pose seenPlace; // Where the camera sees the robot, or null if it can't tell

    private final Map<Problem, Double> since = new EnumMap<>(Problem.class); // When each problem began
    private final Map<Problem, String> messages = new EnumMap<>(Problem.class); // Those that have lasted long enough
    private final ElapsedTime timer = new ElapsedTime();

    /**
     * @param start Where the robot should be, which the follower must already have
     * @param color "Red" or "Blue"
     * @param ballCount Balls that should be loaded
     * @param expectTags Whether the camera always sees tags from there
     */
    SetupWarning(HardwareMap hardwareMap, Robot robot, Pose start, String color, int ballCount, boolean expectTags) {
        this.robot = robot;
        this.start = start;
        this.isRed = color.equals("Red");
        this.ballCount = ballCount;
        this.expectTags = expectTags;
        hubs = hardwareMap.getAll(LynxModule.class);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint"); // The follower updates it
        voltageSensor = hardwareMap.get(VoltageSensor.class, "PenguinHub2");
    }

    /** Call in init_loop(), after follower.update() and robot.checkCamera(). */
    void update(Gamepad gamepad1, Gamepad gamepad2) {
        robot.shooter.updateState();
        robot.intake.updateBallCount();
        checkHubs();
        checkCamera();
        checkPlace();
        checkOdometry();
        checkTurret();
        checkBalls();
        checkBattery();

        if (messages.isEmpty()) robot.indicators.update(false);
        else robot.alarm.signal(gamepad1, gamepad2);
    }

    void show(Telemetry telemetry) {
        if (!messages.isEmpty()) telemetry.addLine("SETUP PROBLEMS: " + messages.size());
        else telemetry.addLine(timer.seconds() < CHECK_SECONDS ? "CHECKING THE SETUP, wait" : "SETUP OK");
        for (String message : messages.values()) telemetry.addLine("  " + message);
        if (seenPlace == null) {
            telemetry.addData("Place", "NOT CHECKED, the camera does not see enough tags");
        } else {
            telemetry.addData("Place", "x %.0f, y %.0f by the camera, should be x %.0f, y %.0f",
                    seenPlace.x(), seenPlace.y(), start.x(), start.y());
        }
        if (!robot.isTurretSwitchSeen() && robot.getTurretSwitchProblem().isEmpty()) {
            telemetry.addData("Turret switch", "NOT CHECKED, turn the turret to it once by hand");
        }
    }

    // ---- The checks

    private void checkHubs() {
        boolean silent = false;
        for (LynxModule hub : hubs) silent |= hub.isNotResponding();
        report(Problem.HUB, silent, "HUB does not answer. Check its power and data cables");
    }

    private void checkCamera() {
        boolean connected = robot.isCameraConnected();
        report(Problem.CAMERA, !connected, "CAMERA is off or unplugged");
        report(Problem.NO_TAGS, connected && expectTags && robot.gameStatus.getDetected().isEmpty(),
                "NO TAGS. Wrong side of the field, turret not at the back, or something in front of the camera");
    }

    /** Compares the place of the robot by the tags with the start of the auto. Can't tell anything without enough tags. */
    private void checkPlace() {
        Pose seen = localizer.update(robot.gameStatus.getTags(), robot.gameStatus.getFrameTime(), robot.follower.pose(), robot.shooter.getState());
        if (seen != null) seenPlace = seen;
        else if (!localizer.isMeasuring()) seenPlace = null; // The robot or the turret was moved

        boolean farAway = seenPlace != null && Field.getDistance(seenPlace, start) > MAX_PLACE_ERROR;
        double turned = seenPlace == null ? 0 : getAngle(seenPlace, start);
        if (farAway) {
            report(Problem.PLACE, true, String.format(Locale.US, "%s. The robot is at x %.0f, y %.0f, this auto starts at x %.0f, y %.0f",
                    isOtherSide(seenPlace) ? "WRONG SIDE OF THE FIELD" : "WRONG PLACE", seenPlace.x(), seenPlace.y(), start.x(), start.y()));
        } else {
            report(Problem.PLACE, Math.abs(turned) > MAX_ANGLE_ERROR,
                    String.format(Locale.US, "TURNED. The robot or its turret is %.0f degrees off", Math.abs(turned)));
        }

        GameState up = seenPlace == null ? null : localizer.getState(isRed);
        GameState expected = isRed ? GameState.RED_SOUTH : GameState.BLUE_NORTH; // At the start of a match
        report(Problem.HIVE, up != null && up != expected, "HIVE is tipped the wrong way, it should be " + expected);
    }

    private void checkOdometry() {
        GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
        Pose pose = robot.follower.pose();
        double moved = Field.getDistance(pose, start), turned = Math.abs(getAngle(pose, start));
        boolean valid = Double.isFinite(moved) && Double.isFinite(turned);
        report(Problem.ODOMETRY, status != GoBildaPinpointDriver.DeviceStatus.READY || !valid, "ODOMETRY does not work: " + status);
        report(Problem.MOVED, valid && (moved > MAX_MOVED_INCHES || turned > MAX_MOVED_ANGLE),
                "ROBOT WAS MOVED after INIT. Place it again, stop and press INIT");
    }

    private void checkTurret() {
        report(Problem.TURRET, Math.abs(robot.getTurretOffset()) > MAX_MOVED_ANGLE,
                "TURRET WAS MOVED after INIT. Turn it to the back, stop and press INIT");
        report(Problem.TURRET_SWITCH, robot.isTurretSwitchOn(),
                "TURRET SWITCH is on. The turret is not at the back, or the switch is broken");
        String problem = robot.getTurretSwitchProblem();
        report(Problem.SWITCH_PLUG, !problem.isEmpty(), "TURRET SWITCH " + problem);
    }

    private void checkBalls() {
        int seen = robot.getSeenBalls();
        report(Problem.BALLS, seen < ballCount,
                String.format(Locale.US, "BALLS. The sensors see %d of %d. Slots without: %s", seen, ballCount, getEmptySlots()));
    }

    private void checkBattery() {
        double voltage = voltageSensor.getVoltage();
        boolean atRest = !robot.isIntakeOn();
        report(Problem.BATTERY, atRest && voltage < MIN_VOLTAGE, String.format(Locale.US, "BATTERY is low, %.1f V", voltage));
    }

    /** Adds a problem once it has lasted long enough, and removes it as soon as it is gone. */
    private void report(Problem problem, boolean wrong, String message) {
        if (!wrong) {
            since.remove(problem);
            messages.remove(problem);
            return;
        }
        if (!since.containsKey(problem)) since.put(problem, timer.seconds());
        if (timer.seconds() - since.get(problem) >= problem.seconds) messages.put(problem, message);
    }

    // ---- Helpers

    private String getEmptySlots() {
        StringBuilder slots = new StringBuilder();
        for (int slot = 1; slot <= 4; slot++) {
            if (!robot.intake.hasBall(slot)) slots.append(slot).append(' ');
        }
        return slots.toString().trim();
    }

    /** Whether the place is in another quarter of the field than the start. */
    private boolean isOtherSide(Pose place) {
        return place.x() > Field.CENTER != start.x() > Field.CENTER || place.y() > Field.CENTER != start.y() > Field.CENTER;
    }

    /** In degrees, -180 to 180. */
    private static double getAngle(Pose a, Pose b) {
        return Math.toDegrees(Field.wrap(a.heading() - b.heading()));
    }
}
