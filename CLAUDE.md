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

**Battery**: `BatteryBuffer` scales power to `NOMINAL_VOLTAGE`. `BatteryBuffer.ENABLED = false` turns it off: every scale is then 1, while the model still predicts for the log. With `Robot`, the voltage comes from `BatteryModel`: a base voltage minus a drop for each motor load (powers and speeds, no current sensor). The coefficients are hardcoded in `BatteryModel.COEFFICIENTS` (least squares fit to 78 runs of December 29); nothing is fitted on the robot, and no file is read. To change them, fit new ones to the battery logs. Only the base follows the measured voltage, in `Robot.update()`, as it depends on the charge: with a fixed base the model was worse than the smoothed voltage. `Robot.update()` also predicts with the new drive powers just before the shooter updates. Without `Robot`, or without a prediction for 0.3 s, it is the smoothed measured voltage. For the next reading, in runs left out of the fit, it had R2 0.98 over all runs (95% confidence 0.969 to 0.985) and 0.95 within runs (0.942 to 0.961). `pedro/BufferedMecanum` uses it for driving, and also limits power while following paths (`MAX_AUTO_POWER`, and `MAX_AUTO_TURN` for turning, as more turning power makes the robot swing around its heading when the loop is slow). `setAutoSpeed()` is a share of `MAX_AUTO_POWER`, so ram speeds change with it. `Shooter` scales its gains, and its feeder except during pulses, with it.

**Battery log**: `BatteryLog` writes voltage, currents, motor powers and speeds, servo commands and the current task to `FIRST/data/BatteryLog-(date).csv` in every loop of the OpModes that use `Robot`, to fit a battery model. `Robot.update()` samples it before any new command. `modelVolts` is what the model expected before it saw `volts`. It costs loop time (`readMs` column); turn it off with `BatteryLog.ENABLED`. Single motor currents take turns (`CURRENTS_PER_LOOP`), and the `rightRear` speed is the turret encoder.

**Turret** is two CR servos driven with the same power, with a hand-written PD + static feedforward loop in `track()`. "Track" mode aims at a field coordinate using the follower pose; "Hold" mode goes to a fixed robot-relative angle.

- The turret encoder is plugged into the `rightRear` drive motor's encoder port, so `Turret` reads it through that motor. Constructing a `Turret` resets that encoder, making the turret's physical position at init the zero.
- `Shooter extends Turret`, so every `Shooter` is also a turret controller with its own target, mode and PD state. `TestRobot` creates both a `Shooter` and a `Turret` on the same servos and only calls `track()` on the latter; `ShooterPowerTesting` uses the turret methods on `Shooter`.
- `setHold()` takes **degrees** (0-360) despite its Javadoc saying radians. `setStartPosition()`, `getState()` and internal errors are in radians; the constructor's `startAngle` is in degrees.
- Positive servo power decreases the turret angle in `Turret` (hence the negative gains). `TurretWithEncoder`, a separate standalone P controller, assumes the opposite sign.
- `getState()` returns a cached value that only changes when `updateState()` runs, which `track()` does internally.
- Both modes wrap the reference into -90° to 270° (`CLIP_ANGLE`), measured from the turret's position at init plus `startAngle`. The state and the error are deliberately not wrapped, so the turret takes the long way round rather than crossing the 270° line. Wrapping either one breaks this. Whether the physical stop is really at 270° has not been confirmed on the robot.
- A non-finite reference (such as a bad pose) makes `track()` command zero power for that loop.

**Field state** comes from AprilTags seen by a Limelight 3A. `GameState` is an enum of four states (red/blue × south/north), each with its list of valid tag IDs: red south 34-37, red north 30-33, blue south 38-41, blue north 42-45. `GameStatus` owns the camera (hardware name `limelight`, pipeline 0) and works out the current state.

- Both tag clusters of a hive face the side of its raised cell, so which ID is visible does not tell the state. From at least 36 in from the hive line (y = 72), any visible tag of the alliance means the cell on the robot's side is up, and after a tip no tag is visible from there. `GameStatus` therefore reports a tip when tags stay missing for 0.8 s while the camera (mounted on the turret) points at the hive (the count restarts on the other side of the hive line), within 4 in of a place that saw them or was announced with `Robot.expectTagsAt()`. `Robot` records every run in `FIRST/data/RunLog-(date).csv` on the Control Hub (camera link, tags, pose, turret, shooter, battery), and saves camera images on the Limelight at each event.
- Call `gameStatus.update(pose, turretAngle)` once per loop. It returns null when the state can't be told (too close, camera not connected, or a new place without tags); `Robot` then keeps the last state.
- The constructor's `color` is a case-sensitive string: `"Red"` is red and anything else is blue.
- `Robot` uses it. The tip detection has only been simulated, not tested on the robot.

**TeleOp**: `RedTeleOp` drives the red side with `Robot`. `BlueTeleOp` extends it and only changes the hive to track, so changes to `RedTeleOp` apply to both. It does not depend on any auto. `FieldRoute` makes paths from anywhere around the hive frame. It starts from the pose that the last auto saved (`Robot.loadAutoEndPose()`), or from the fixed `START` if that is older than `MAX_AUTO_AGE`. The PS button sets the pose to `START`. The turret angle is not handed over: it must be at 180° at init. It shoots from anywhere. The lights of the balls turn purple (`Robot.canShoot()`) with the turret within 25° of the back and the robot in the 2 by 2 tiles north or south of the hive. `Shooter.getState()` is about -180° there, not 180°. `Robot` keeps the flywheel at speed (`preShoot()`) from the first ball in slot 1 until the balls are gone, except with the flower intake down. This also applies to autos.

**Hive protection**: in TeleOp, drive with `robot.drive(forward, strafe, turn)`, not `follower.manual()`. It keeps the whole robot (10 in front, 8 back, 8 each side of the odometry center, plus `FLOWER_REACH` while the flower intake is down) off the hive sides, the lines x = 48 and x = 96 from y = 52 to 92. It keeps `lineMargin` (1.5 in) free, and `cornerMargin` (1 in) more around the four ends of these lines. It limits only the speed toward a line, and turns itself off for a line that is over 3 in inside the robot, as the pose must then be wrong. It depends on the pose. Autos and followed paths do not use it; `FieldRoute` takes the front length instead. `FLOWER_REACH` (9 in) is an estimate from the team. Only simulated, not tested on the robot.

**Flower intake in autos**: it reaches about 19 in from the odometry center when down, so lower it only with that much room to a wall, and turn or move sideways only after the robot has backed out of the flower. `BlueNorthAuto` and `BlueNorthAutoGarden` keep it down from the first flower until the end. Their paths therefore turn well north of the hive before going under it, shoot at the north from `NORTH_NEAR` and not next to the wall, and park facing south. Check new paths with the 19 in reach. `Robot.shootWhileCollecting()` takes in balls and shoots them right away, until `stop()`. It starts to feed as soon as the wheel is near its velocity (`Shooter.startQuickFire()`), so call `preShoot()` well before it. A normal `shoot()` keeps the front intake off.

**Early tip detection**: `BlueNorthAuto`, `BlueNorthAutoGarden` and `RedSouthAuto` use `Robot.seesTip()`: the tags missing for 0.4 s from where they should be visible, or, around the east flower, tags 42 and 43 being lower in the picture than on a raised cell (`LOW_TAG`). They stay visible there after a tip, as real logs show, and may be hidden before one. It then goes straight to the south, east of the hive. If it saw no tip, it checks from `NORTH_NEAR`. `seesTip()` is less certain than `getGameState()` and never changes it by itself. `LOW_TAG` fits only this camera mount and was only measured on the blue north side, and was checked against five real runs.

**Red south auto**: `RedSouthAuto` is `BlueNorthAuto` with the field turned by half a turn (x and y are 144 minus the blue ones, headings plus 180°, north and south swapped, east and west swapped). It is a separate copy, so make changes in both. It differs in two ways: it always finishes the preloads, as the camera saw the tags only now and then from the start in four real runs of December 29, which looked like a tip and cancelled the shot; and it pushes 2 in deeper into the north flower. `GameStatus` does the same for `seesTip()`: red uses tags 34 and 35 around the west flower with the blue `LOW_TAG` value. These changes were only simulated.

**Time at the flowers**: `BlueNorthAuto`, `BlueNorthAutoGarden` and `RedSouthAuto` ram a flower once, wait 1.5 s, back out 8 in from where the flower stopped the robot, go 5 in forward again and stay (`BACK_INCHES`, `RETURN_INCHES`), as the team wants no repeated ramming. They leave the east flower as soon as the robot is full. At the south flower they shoot only from the way back in on. In earlier real runs, balls only came in when the robot backed off. The robot stopped at x = 128 and y = 17 against the flowers, and should stop 1 in earlier now that the flower intake reaches 1 in farther. Driving from the south flower into the loading zone took about 2 s. `Robot.shootLoaded()` skips the wait for the balls to settle, for shots after a drive with the intake on.

**Garden auto**: `BlueNorthAutoGarden` starts like `BlueNorthAuto` and uses its velocities, flower positions and most shooting spots, but its `NORTH_NEAR` is at y = 109.5 and not 125. First it takes in the row of four pollen in the north east corner: it slides east at 45° with its left front corner on the north wall until its right front corner is at the east wall, then turns to face east with both corners staying on the walls (`trapPollen()`, `getCornerPose()`), which traps the pollen in front of the intake. This uses `Robot.FRONT` and `Robot.SIDE`, and `WALL_PRESS` sets how hard it presses. If `seesTip()` saw a tip on the way, it goes from there straight to the south, east of the hive. If not, it comes back to `NORTH_NEAR` and checks again. The game state is not used in that corner, as the camera saw the tags there only about a third of the time in real runs. At the flowers it does the same as `BlueNorthAuto` (`ramAgain()`). After a tip it mostly stays at the south flower until it parks, as there is no time to shoot after the east one. It leaves for parking at a time that depends on how far away it is (`getParkSeconds()`). This version was only simulated.

**Blue south auto**: `BlueSouthAuto` is for a partner that tips the hive from the north. It lines up with the south flower (`SOUTH`), lowers the flower intake and waits there until the camera sees a tag, which means that the south cell is up. After `TIP_WAIT_SECONDS` it fires the preloads from there and does the same at the flower as `BlueNorthAuto`. The game state is set to `BLUE_SOUTH` from init on, only so that the turret and the wheel get ready; `southUp` tells whether the camera has really seen it. It never shoots without a tip or without the camera, and then parks with the preloads. It uses the same flower and parking spot as `BlueNorthAuto`, so a partner must stay away from both. Only simulated, not tested on the robot.

**Ending a run**: every OpMode that uses `Robot` must call `robot.end()` in its `stop()`, before `robot.close()`. It turns the turret to 180° and, in an auto, saves the pose to `FIRST/data/AutoEndPose.csv` on the Control Hub, which `RedTeleOp` starts from. The SDK blocks motors and servos before it calls `stop()`, so the turret only turns if `end()` is also called while the loop still runs. The autos do that; in `RedTeleOp` the turret does not move when it is stopped.

**Tuning OpModes**: `ShooterTuner` (flywheel PIDF, accesses hardware directly), `ShooterPowerTesting`, `TurretSysID` (excites the turret and logs to `FIRST/data/TurretSysID.csv` on the Control Hub), and `TurretCalibrationOpMode` (analog voltage regression, from before the turret used the encoder). `ShooterTuner` and `Shooter` hold separate PIDF gains, so tuned values must be copied over by hand.

**Firing** is in `Shooter`, with its settings in `ShooterConfig` (live in FTC Dashboard). The wheel holds a constant velocity and the feeder is pulsed, one ball per pulse, so the wheel recovers between balls. This was tuned on the robot to about 95% accuracy and replaced reference shaping (a planned velocity curve per ball count, last in git at 9b006f2).

- `Shooter.feed()` starts each pulse from the loop, and a background task (`endPulse()`) ends it. Never block the loop for a pulse, since driving and turret control must keep running during a shot. Never time its end in the loop either: `Robot` loops take about 30-70 ms, too uneven for a 70 ms pulse.
- Feeder pulses are not battery corrected, because they were tuned without that. The feeder does not feed below 0.75 power.
- `FEED_SECONDS` must leave room for every pulse: a new one starts at least `PULSE_GAP_SECONDS` after the last, and none start in the final 0.25 s.
- `ShooterPowerTesting` fires with the same code (X), with the bumpers changing the velocity bias.

Hardware names passed to `hardwareMap.get` / Pedro config must match the robot configuration on the Control Hub, which is not in this repo.

## Website

`website/` is the team website, which documents this code: `site/` is the finished site and `source/` makes it. The same pages are the claude.ai artifact "CTRL+Z 25718" (slug `09aa88f7-a4a4-482a-ab50-718a668625a1`).

**After every change to the robot code, update the website in the same piece of work, without being asked.** The steps are in `website/README.md`: correct the texts, numbers, calculators and diagrams that the change made wrong, build, check, and republish the changed files to the artifact if its tools are available and it belongs to the user. Commit the website together with the code when the user asks for a commit. On the team's computer, Node and Archify are in `website/.tools/` (gitignored).

## Git history

Recent commits titled "Merge remote-tracking branch 'upstream/master'" are ordinary single-parent commits containing the team's own work. Use `git show --stat` or `git log -- <path>` to find changes rather than relying on the messages.
