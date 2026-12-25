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

**Subsystems** (`Intake`, `Shooter`, `Turret`) are plain classes that look up their hardware in the constructor. OpModes set state on them, and most output is only written when the per-loop method is called: `intake.updateIntake()`, `shooter.updateShooter()` (feeder only; the flywheel is commanded immediately), `turret.track()`, and `follower.update()` before `track()`. `TestRobot` is the OpMode that integrates all of them.

**Drive and localization** come from Pedro Pathing. `pedro/Constants.create(hardwareMap)` builds the `Follower` (goBILDA Pinpoint localizer, mecanum drivetrain, Foresight algorithm). Robot-specific tuned values live in `pedro/Constants.java`. `pedro/Tuning.java` registers the enabled `@Tuner` procedures; `pedro/procedures/` is Pedro quickstart code, including tuners for localizers this robot does not use.

**Turret** is two CR servos driven with the same power, with a hand-written PD + static feedforward loop in `track()`. "Track" mode aims at a field coordinate using the follower pose; "Hold" mode goes to a fixed robot-relative angle.

- The turret encoder is plugged into the `rightRear` drive motor's encoder port, so `Turret` reads it through that motor. Constructing a `Turret` resets that encoder, making the turret's physical position at init the zero.
- `Shooter extends Turret`, so every `Shooter` is also a turret controller with its own target, mode and PD state. `TestRobot` creates both a `Shooter` and a `Turret` on the same servos and only calls `track()` on the latter; `ShooterPowerTesting` uses the turret methods on `Shooter`.
- `setHold()` takes **degrees** (0-360) despite its Javadoc saying radians. `setStartPosition()`, `getState()` and internal errors are in radians; the constructor's `startAngle` is in degrees.
- Positive servo power decreases the turret angle in `Turret` (hence the negative gains). `TurretWithEncoder`, a separate standalone P controller, assumes the opposite sign.
- `getState()` returns a cached value that only changes when `updateState()` runs, which `track()` does internally.
- Both modes wrap the reference into -90° to 270° (`CLIP_ANGLE`), measured from the turret's position at init plus `startAngle`. The state and the error are deliberately not wrapped, so the turret takes the long way round rather than crossing the 270° line. Wrapping either one breaks this. Whether the physical stop is really at 270° has not been confirmed on the robot.
- A non-finite reference (such as a bad pose) makes `track()` command zero power for that loop.

**Field state** comes from AprilTags seen by a Limelight 3A. `GameState` is an enum of four states (red/blue × south/north), each with its list of valid tag IDs: red south 42-45, red north 38-41, blue south 46-49, blue north 50-53. `GameStatus` owns the camera (hardware name `limelight`, pipeline 0) and works out the current state.

- Call `gameStatus.update()` once per loop; it polls the camera and returns the state. Only the given alliance's two states are considered, south is checked before north, and the last state is kept when no matching tag is visible.
- The constructor's `color` is a case-sensitive string: `"Red"` is red and anything else is blue. The state before any detection is red south or blue north.
- No OpMode uses `GameStatus` yet, and it has not been tested on the robot.

**Tuning OpModes**: `ShooterTuner` (flywheel PIDF, accesses hardware directly), `ShooterPowerTesting`, `TurretSysID` (excites the turret and logs to `FIRST/data/TurretSysID.csv` on the Control Hub), and `TurretCalibrationOpMode` (analog voltage regression, from before the turret used the encoder). `ShooterTuner` and `Shooter` hold separate PIDF gains, so tuned values must be copied over by hand.

**Reference shaping** (`shaping/` package, needs FTC Dashboard) is three OpModes run in order: `ShooterSystemID` fits a first order power-to-velocity model, `ShooterBaseline` averages several runs at a constant reference, and `ShooterShaped` fires with a reference planned from both. `FiringOpMode` is the shared load/spin up/fire flow and `ShapingConfig` holds the Dashboard settings.

- Steps pass data through files in `FIRST/data` on the Control Hub (`ShapingFiles`). The model is shared; everything else has one file per ball count, such as `ShooterBaseline3.csv`. Saving a new model or baseline deletes the learned data and planned reference derived from it.
- `MatchReference1.csv` to `MatchReference4.csv` are the references for matches. Tuning never changes them except when D-pad up is pressed in step 3. Match code reads them with `new ShapedShots().forBalls(n)`, which returns null if none was saved.
- Step 3 takes the target, gains and feeder power from the baseline file, not from `ShapingConfig`. The gains default to `Shooter.KP` and `Shooter.KF`.
- With P = 85 the hub already saturates about 86 ticks/s below a 1500 target, so raising the reference after a ball does nothing. `ReferenceShaper` therefore plans power within 0-100% over the whole run. It always aims for the baseline's target.
- Step 3 learns after every attempt: the attempt is blended into the history (`ShooterRun.blend()`, `LEARNING_RATE`) and the reference is replanned from it. Learning only from the latest attempt was worse in simulation because it follows noise.
- `PEAK_WEIGHT` and `SLOW_WEIGHT` set how much the largest and the too-slow errors count. Peak weight alone does little because the motor is already at full power in the dip; slow weight is what deepens the early boost. Where the plan is at full power the reference is deliberately set above it.
- While firing, the feeder and back intake run and the front intake is off. The baseline and shaped runs must feed identically, so a change to feeding needs a new baseline.
- Individual shots are deliberately not detected: single velocity readings are noisy by an encoder step (20 ticks/s) or more, so small drops can't be labelled reliably. Instead, repeated runs are averaged (`ShooterRun.average()`) and `ReferenceShaper` holds the speed for the whole time from the feeder starting to the end of the run.
- `RunChart` draws the runs and their average on the Dashboard Field view.
- `ShooterModel`, `ShooterRun` and `ReferenceShaper` have no Android imports, so they can be compiled and simulated on a PC.
- No match OpMode uses the shaped references yet.

Hardware names passed to `hardwareMap.get` / Pedro config must match the robot configuration on the Control Hub, which is not in this repo.

## Git history

Recent commits titled "Merge remote-tracking branch 'upstream/master'" are ordinary single-parent commits containing the team's own work. Use `git show --stat` or `git log -- <path>` to find changes rather than relying on the messages.
