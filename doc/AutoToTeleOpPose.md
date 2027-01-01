# Removed: auto hands its end position to TeleOp

Removed on December 31, 2026, and replaced on the same day by static variables (`LastAuto`) together with the camera (`PositionFinder`, `TagLocalizer`). This file describes what was there. The code of `AutoEndPose` was never committed, so the copy below is the only one in the repository.

## What it did

1. **At the end of an auto**, `Robot.end()` wrote the position of the robot to `FIRST/data/AutoEndPose.csv` on the Control Hub.
2. **At init of TeleOp**, `RedTeleOp.init()` (and `BlueTeleOp`, which extends it) read that file and gave the position to the follower. Without a usable file it used the fixed start.

## What happens now

- An auto saves its position, color and game state in the static variables of `LastAuto` in every loop, and TeleOp starts with them. They count for 300 s and are lost when the Robot Controller app restarts.
- The first time that the camera measures the position from the AprilTags of the hives, that replaces the one from the auto. Later it only warns if the two do not match.
- Without a saved position, TeleOp does not know where it is until the camera has measured.
- The PS button still sets the fixed position `START_X`, `START_Y`, `START_HEADING` in `RedTeleOp` (x 8.625, y 10.5, heading -90 degrees, for both colors), for when the camera does not work.
- An old `AutoEndPose.csv` may still be on the Control Hub. Nothing reads it.

The run log (`RunLog-(date).csv`), the battery log (`BatteryLog-(date).csv`) and `TurretSysID.csv` are not part of this and still work as before. No OpMode reads them back.

## The rules it followed

Saving:
- Only in autos (`isAuto` in `Robot`), and only if `Robot.update()` had run at least once (`started`). An auto that was only initialized and then stopped did not replace the file.
- `Robot.end()` runs twice in an auto, so the file was written twice: when the auto starts to park, and again in `stop()`. The second time replaced the first with the final position. The first was the fallback if the second never came.
- A position that was not finite was not saved, so the last good file stayed.
- A failed write was only logged ("Could not save the position"). It never stopped the robot.

Loading:
- Only once, at init, before `Robot` was made.
- Not if the file was older than `MAX_AUTO_AGE` (300 s, by the time the file was last written), as it was then probably from another match.
- Any error, such as a missing, empty or broken file, gave null, and TeleOp used the fixed start.
- The telemetry line "Position from" showed "END OF THE LAST AUTO" or "FIXED START", at init and while running.
- The PS button changed to the fixed start at any time. This is still there.

Not handed over: the turret angle. The turret must face the back (180 degrees) at init of every OpMode, before and after this change. The color was not in the file either, so a blue TeleOp would also have used the position of a red auto.

## File format

```
x,y,heading
130.00,28.00,-90.00
```

Inches from the south west corner, and degrees (0 is east, 90 is north).

## The removed code

### Robot.java

```java
private boolean started = false; // Whether update() was called

public void update() {
    started = true;
    ...
}

public void end() {
    if (isAuto && started) AutoEndPose.save(follower.pose()); // First line of end()
    ...
}
```

### RedTeleOp.java

```java
public static double MAX_AUTO_AGE = 300; // Seconds. An older position is probably from another match

private String startedFrom; // For telemetry

public void init() {
    follower = Constants.create(hardwareMap);
    Pose autoEnd = AutoEndPose.load(MAX_AUTO_AGE);
    if (autoEnd != null) {
        follower.setPose(autoEnd);
        startedFrom = "END OF THE LAST AUTO";
    } else {
        resetToStart();
    }
    ...
}

private void resetToStart() {
    follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING)));
    startedFrom = "FIXED START";
}

// In showInitTelemetry() and showTelemetry()
telemetry.addData("Position from", startedFrom);
```

### AutoEndPose.java, the whole file

```java
package org.firstinspires.ftc.teamcode;

import android.os.Environment;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.RobotLog;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;
import java.util.Scanner;

/** The position at the end of an auto, in FIRST/data/AutoEndPose.csv, so that TeleOp can start from it. */
class AutoEndPose {
    /** Replaces the last saved position. In inches from the south west corner and degrees. */
    static void save(Pose pose) {
        if (!Double.isFinite(pose.x()) || !Double.isFinite(pose.y()) || !Double.isFinite(pose.heading())) return;
        File file = getFile();
        file.getParentFile().mkdirs();
        try (FileWriter writer = new FileWriter(file)) {
            writer.write(String.format(Locale.US, "x,y,heading\n%.2f,%.2f,%.2f\n", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        } catch (IOException e) {
            RobotLog.ee("Robot", e, "Could not save the position");
        }
    }

    /** @return The saved position, or null if there is none or if it is older than this */
    static Pose load(double maxAgeSeconds) {
        File file = getFile();
        double age = (System.currentTimeMillis() - file.lastModified()) / 1000.0;
        if (!file.exists() || age > maxAgeSeconds) return null;
        try (Scanner scanner = new Scanner(file)) {
            scanner.nextLine(); // Column names
            String[] values = scanner.nextLine().split(",");
            return new Pose(Double.parseDouble(values[0]), Double.parseDouble(values[1]), Math.toRadians(Double.parseDouble(values[2])));
        } catch (IOException | RuntimeException e) { // Also an incomplete file
            RobotLog.ee("Robot", e, "Could not read the position");
            return null;
        }
    }

    private static File getFile() {
        return new File(Environment.getExternalStorageDirectory(), "FIRST/data/AutoEndPose.csv");
    }
}
```

## The old diagram

The diagram of the old workflow is `website/source/diagrams/pose-handoff.json` in commit 0d5793e.
