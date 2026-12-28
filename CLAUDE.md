# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

FTC team 25718 (CTRL+Z) robot code for the BIOBUZZ (2026-2027) season, built on the FTC SDK 12.0 and the Pedro Pathing 3.x quickstart.

## Build and deploy

```
./gradlew :TeamCode:assembleDebug     # build the robot controller APK (also the compile check)
./gradlew :TeamCode:installDebug      # build and install on a connected Control Hub (adb over USB or Wi-Fi)
```

- Needs JDK 17-25 to run Gradle 9.1 (set `JAVA_HOME`; the `java` on PATH may be Java 8) and an Android SDK via `ANDROID_HOME` or `sdk.dir` in `local.properties` (gitignored).
- Source level is Java 8: no `var`, records, switch expressions or text blocks.
- There are no unit tests. Behaviour is verified by running `@TeleOp` OpModes on the robot, so a successful compile says nothing about whether a control change works.

## Where code goes

- `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` is the team's code.
- `FtcRobotController/` is the stock SDK app; leave it alone. Its `external/samples` directory is the reference for SDK usage. To use a sample, copy it into TeamCode and remove `@Disabled`.
- Add libraries in `build.dependencies.gradle`. Avoid editing `build.common.gradle`, which SDK updates replace.

## Architecture

**Subsystems** (`Intake`, `Shooter`, `Turret`, `RGBIndicators`) are plain classes that look up their hardware in the constructor. OpModes set state on them, and most output is only written when the per-loop method is called: `intake.updateIntake()`, `indicators.updateIndicators()` (after it), `shooter.updateShooter()` (feeder only; the flywheel is commanded immediately), `turret.track()`, and `follower.update()` before `track()`. `TestRobot` is the OpMode that integrates all of them.

**Drive and localization** come from Pedro Pathing. `pedro/Constants.create(hardwareMap)` builds the `Follower` (goBILDA Pinpoint localizer, mecanum drivetrain, Foresight algorithm). Robot-specific tuned values live in `pedro/Constants.java`. `pedro/Tuning.java` registers the enabled `@Tuner` procedures; `pedro/procedures/` is Pedro quickstart code, including tuners for localizers this robot does not use.

**Battery**: `BatteryBuffer` scales power to `NOMINAL_VOLTAGE`. `pedro/BufferedMecanum` uses it for driving, and also limits power while following paths (`MAX_AUTO_POWER`). `Shooter` scales its gains, and its feeder except during pulses, with it.

**Turret** is two CR servos driven with the same power, with a hand-written PD + static feedforward loop in `track()`. "Track" mode aims at a field coordinate using the follower pose; "Hold" mode goes to a fixed robot-relative angle.

- The turret encoder is plugged into the `rightRear` drive motor's encoder port, so `Turret` reads it through that motor. Constructing a `Turret` resets that encoder, making the turret's physical position at init the zero.
- `Shooter extends Turret`, so every `Shooter` is also a turret controller with its own target, mode and PD state. `TestRobot` creates both a `Shooter` and a `Turret` on the same servos and only calls `track()` on the latter; `ShooterPowerTesting` uses the turret methods on `Shooter`.
- `setHold()` takes **degrees** (0-360) despite its Javadoc saying radians. `setStartPosition()`, `getState()` and internal errors are in radians; the constructor's `startAngle` is in degrees.
- Positive servo power decreases the turret angle in `Turret` (hence the negative gains). `TurretWithEncoder`, a separate standalone P controller, assumes the opposite sign.
- `getState()` returns a cached value that only changes when `updateState()` runs, which `track()` does internally.
- Both modes wrap the reference into -90° to 270° (`CLIP_ANGLE`), measured from the turret's position at init plus `startAngle`. The state and the error are deliberately not wrapped, so the turret takes the long way round rather than crossing the 270° line. Wrapping either one breaks this. Whether the physical stop is really at 270° has not been confirmed on the robot.
- A non-finite reference (such as a bad pose) makes `track()` command zero power for that loop.

**Field state** comes from AprilTags seen by a Limelight 3A. `GameState` is an enum of four states (red/blue × south/north), each with its list of valid tag IDs: red south 34-37, red north 30-33, blue south 38-41, blue north 42-45. `GameStatus` owns the camera (hardware name `limelight`, pipeline 0) and works out the current state.

- Both tag clusters of a hive face the side of its raised cell, so which ID is visible does not tell the state. From at least 42 in from the hive line (y = 72), any visible tag of the alliance means the cell on the robot's side is up, and after a tip no tag is visible from there. `GameStatus` therefore reports a tip when tags stay missing for 1 s while the camera (mounted on the turret) points at the hive, within 4 in of a place that saw them. `Robot` records every run in `FIRST/data/RunLog-(date).csv` on the Control Hub (camera link, tags, pose, turret, shooter, battery), and saves camera images on the Limelight at each event.
- Call `gameStatus.update(pose, turretAngle)` once per loop. It returns null when the state can't be told (too close, camera not connected, or a new place without tags); `Robot` then keeps the last state.
- The constructor's `color` is a case-sensitive string: `"Red"` is red and anything else is blue.
- `Robot` uses it. The tip detection has only been simulated, not tested on the robot.

**TeleOp**: `RedTeleOp` drives the red side with `Robot`. It does not depend on any auto. `FieldRoute` makes paths from anywhere around the hive frame. It starts from a fixed pose with the turret at 180°, and does not take over pose or turret angle from an auto. It shoots from anywhere. The lights of the balls turn purple (`Robot.canShoot()`) with the turret within 25° of the back and the robot in the 2 by 2 tiles north or south of the hive. `Shooter.getState()` is about -180° there, not 180°. `Robot` keeps the flywheel at speed (`preShoot()`) from the first ball in slot 1 until the balls are gone, except with the flower intake down. This also applies to autos.

**Hive protection**: in TeleOp, drive with `robot.drive(forward, strafe, turn)`, not `follower.manual()`. It keeps the whole robot (10 in front, 8 back, 8 each side of the odometry center, plus `FLOWER_REACH` while the flower intake is down) off the hive sides, the lines x = 48 and x = 96 from y = 52 to 92. It limits only the speed toward a line, and turns itself off for a line that is over 3 in inside the robot, as the pose must then be wrong. It depends on the pose. Autos and followed paths do not use it; `FieldRoute` takes the front length instead. `FLOWER_REACH` is a guess until measured. Only simulated, not tested on the robot.

**Ending a run**: every OpMode that uses `Robot` must call `robot.end()` in its `stop()`, before `robot.close()`. It turns the turret to 180° and, in an auto, saves the pose to `FIRST/data/AutoEndPose.csv` on the Control Hub (nothing reads it yet). The SDK blocks motors and servos before it calls `stop()`, so the turret only turns if `end()` is also called while the loop still runs. The autos do that; in `RedTeleOp` the turret does not move when it is stopped.

**Tuning OpModes**: `ShooterTuner` (flywheel PIDF, accesses hardware directly), `ShooterPowerTesting`, `TurretSysID` (excites the turret and logs to `FIRST/data/TurretSysID.csv` on the Control Hub), and `TurretCalibrationOpMode` (analog voltage regression, from before the turret used the encoder). `ShooterTuner` and `Shooter` hold separate PIDF gains, so tuned values must be copied over by hand.

**Firing** is in `Shooter`, with its settings in `ShooterConfig` (live in FTC Dashboard). The wheel holds a constant velocity and the feeder is pulsed, one ball per pulse, so the wheel recovers between balls. This was tuned on the robot to about 95% accuracy and replaced reference shaping (a planned velocity curve per ball count, last in git at 9b006f2).

- `Shooter.feed()` starts each pulse from the loop, and a background task (`endPulse()`) ends it. Never block the loop for a pulse, since driving and turret control must keep running during a shot. Never time its end in the loop either: `Robot` loops take about 30-70 ms, too uneven for a 70 ms pulse.
- Feeder pulses are not battery corrected, because they were tuned without that. The feeder does not feed below 0.75 power.
- `FEED_SECONDS` must leave room for every pulse: a new one starts at least `PULSE_GAP_SECONDS` after the last, and none start in the final 0.25 s.
- `ShooterPowerTesting` fires with the same code (X), with the bumpers changing the velocity bias.

Hardware names passed to `hardwareMap.get` / Pedro config must match the robot configuration on the Control Hub, which is not in this repo.

## Git history

Recent commits titled "Merge remote-tracking branch 'upstream/master'" are ordinary single-parent commits containing the team's own work. Use `git show --stat` or `git log -- <path>` to find changes rather than relying on the messages.
