## TeamCode Module

<<<<<<< HEAD
**Modification Test!!

Welcome!
=======
Welcome folks!!
>>>>>>> 05b329536085b4580c3a865ef1383f2c11839e33

This module, TeamCode, is the place where you will write/paste the code for your team's
robot controller App. This module is currently empty (a clean slate) but the
process for adding OpModes is straightforward.

## Creating your own OpModes

The easiest way to create your own OpMode is to copy a Sample OpMode and make it your own.

Sample opmodes exist in the FtcRobotController module.
To locate these samples, find the FtcRobotController module in the "Project/Android" tab.

Expand the following tree elements:
 FtcRobotController/java/org.firstinspires.ftc.robotcontroller/external/samples

### Naming of Samples

To gain a better understanding of how the samples are organized, and how to interpret the
naming system, it will help to understand the conventions that were used during their creation.

These conventions are described (in detail) in the sample_conventions.md file in this folder.

To summarize: A range of different samples classes will reside in the java/external/samples.
The class names will follow a naming convention which indicates the purpose of each class.
The prefix of the name will be one of the following:

Basic:  	This is a minimally functional OpMode used to illustrate the skeleton/structure
            of a particular style of OpMode.  These are bare bones examples.

Sensor:    	This is a Sample OpMode that shows how to use a specific sensor.
            It is not intended to drive a functioning robot, it is simply showing the minimal code
            required to read and display the sensor values.

Robot:	    This is a Sample OpMode that assumes a simple two-motor (differential) drive base.
            It may be used to provide a common baseline driving OpMode, or
            to demonstrate how a particular sensor or concept can be used to navigate.

Concept:	This is a sample OpMode that illustrates performing a specific function or concept.
            These may be complex, but their operation should be explained clearly in the comments,
            or the comments should reference an external doc, guide or tutorial.
            Each OpMode should try to only demonstrate a single concept so they are easy to
            locate based on their name.  These OpModes may not produce a drivable robot.

After the prefix, other conventions will apply:

* Sensor class names are constructed as:    Sensor - Company - Type
* Robot class names are constructed as:     Robot - Mode - Action - OpModetype
* Concept class names are constructed as:   Concept - Topic - OpModetype

Once you are familiar with the range of samples available, you can choose one to be the
basis for your own robot.  In all cases, the desired sample(s) needs to be copied into
your TeamCode module to be used.

This is done inside Android Studio directly, using the following steps:

 1) Locate the desired sample class in the Project/Android tree.

 2) Right click on the sample class and select "Copy"

 3) Expand the  TeamCode/java folder

 4) Right click on the org.firstinspires.ftc.teamcode folder and select "Paste"

 5) You will be prompted for a class name for the copy.
    Choose something meaningful based on the purpose of this class.
    Start with a capital letter, and remember that there may be more similar classes later.

Once your copy has been created, you should prepare it for use on your robot.
This is done by adjusting the OpMode's name, and enabling it to be displayed on the
Driver Station's OpMode list.

Each OpMode sample class begins with several lines of code like the ones shown below:

```
 @TeleOp(name="Template: Linear OpMode", group="Linear Opmode")
 @Disabled
```

The name that will appear on the driver station's "opmode list" is defined by the code:
 ``name="Template: Linear OpMode"``
You can change what appears between the quotes to better describe your opmode.
The "group=" portion of the code can be used to help organize your list of OpModes.

As shown, the current OpMode will NOT appear on the driver station's OpMode list because of the
  ``@Disabled`` annotation which has been included.
This line can simply be deleted , or commented out, to make the OpMode visible.



## ADVANCED Multi-Team App management:  Cloning the TeamCode Module

In some situations, you have multiple teams in your club and you want them to all share
a common code organization, with each being able to *see* the others code but each having
their own team module with their own code that they maintain themselves.

In this situation, you might wish to clone the TeamCode module, once for each of these teams.
Each of the clones would then appear along side each other in the Android Studio module list,
together with the FtcRobotController module (and the original TeamCode module).

Selective Team phones can then be programmed by selecting the desired Module from the pulldown list
prior to clicking to the green Run arrow.

Warning:  This is not for the inexperienced Software developer.
You will need to be comfortable with File manipulations and managing Android Studio Modules.
These changes are performed OUTSIDE of Android Studios, so close Android Studios before you do this.
 
Also.. Make a full project backup before you start this :)

To clone TeamCode, do the following:

Note: Some names start with "Team" and others start with "team".  This is intentional.

1)  Using your operating system file management tools, copy the whole "TeamCode"
    folder to a sibling folder with a corresponding new name, eg: "Team0417".

2)  In the new Team0417 folder, delete the TeamCode.iml file.

3)  the new Team0417 folder, rename the "src/main/java/org/firstinspires/ftc/teamcode" folder
    to a matching name with a lowercase 'team' eg:  "team0417".

4)  In the new Team0417/src/main folder, edit the "AndroidManifest.xml" file, change the line that contains
         package="org.firstinspires.ftc.teamcode"
    to be
         package="org.firstinspires.ftc.team0417"

5)  Add:    include ':Team0417' to the "/settings.gradle" file.
    
6)  Open up Android Studios and clean out any old files by using the menu to "Build/Clean Project""


FTC AprilTag turret alignment
Ariel Fu · Version 1.1

Install in TeamCode
Copy TurretConstants.java, TurretAligner.java, and FtcTurret.java to TeamCode/src/main/java/org/firstinspires/ftc/teamcode/. The adapter uses FTC Vision SDK 12 and accepts three odometry values from your OpMode, so its imports work independently of the PedroPathing version. Use the same follower instance that drives your autonomous path.

In an iterative OpMode, initialize the turret after creating the follower and any existing Shooter. In a linear OpMode, put the same loop inside your existing active loop and close the turret with try-with-resources.

// OpMode field
private FtcTurret turret;

// init(), after initializing follower and Shooter
turret = new FtcTurret(hardwareMap);

// loop(), once per iteration
follower.update();
// PedroPathing 3.x
com.pedropathing.math.Pose pose = follower.pose();
TurretAligner.State aim = turret.update(pose.x(), pose.y(), pose.heading());
telemetry.addData("AprilTag ID", aim.tagId);
telemetry.addData("Tracking", aim.tracking);
telemetry.addData("Raw / filtered bearing (deg)", "%.2f / %.2f",
aim.rawBearingDeg, aim.filteredBearingDeg);
telemetry.addData("Turret angle (deg)", aim.turretDeg);
telemetry.update();

// stop()
turret.close();
For PedroPathing 2.x, replace the two PedroPathing 3.x pose lines with:

com.pedropathing.geometry.Pose pose = follower.getPose();
TurretAligner.State aim = turret.update(pose.getX(), pose.getY(), pose.getHeading());
FTC SDK 12 exposes individual tag IDs on AprilTagSingleDetection. The adapter uses single-tag detections because the controller aims at the individual tag center. The SDK emits a cluster result for tags in a configured cluster. For pre-12 SDKs, remove the AprilTagSingleDetection import and replace the body of the detection loop in translations with:

if (detection.ftcPose == null) continue;
tags.add(new TurretAligner.Tag(detection.id, detection.ftcPose.x, detection.ftcPose.y));
If WebcamName is unresolved, check the FTC import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName and sync the FTC Android Studio project with Gradle. If TurretConstants.WEBCAM is unresolved, copy TurretConstants.java into the same package. Its string must match the webcam name in the Robot Controller configuration. A configuration name mismatch appears at runtime.

Give the turret adapter sole ownership of both servo positions during alignment. The supplied Shooter's constructor can still run before turret initialization. Skip Shooter calls that adjust turret position while alignment is active. The adapter owns its VisionPortal. If your OpMode already owns a portal for this webcam, integrate the processor into that portal and route its fresh frames into TurretAligner.frame.

Set the camera name and target IDs in the constants. If the selected IDs lack FTC tag metadata, pass an AprilTagProcessor configured with an AprilTag library that includes each ID and its physical tag size. Tags without a valid translation are skipped. The camera must turn with the turret. Positive bearing points to camera right. Check CAMERA_SIGN, servo directions, neutrals, travel, and limits with the mechanism unloaded before running both servos under load. The starting values assume both servos accept the same increasing command, as in the supplied Shooter. AIM_BEARING_DEG lets you calibrate a fixed yaw offset.

Control and state
FTC pose translation gives camera-relative right and forward displacement in the same distance unit. Horizontal bearing is atan2(right, forward) × 180/π. The selected tag ID is available in telemetry. An empty or unusable frame immediately holds the last position demand. A stalled stream holds after the configured age cutoff, initially 150 ms. On reacquisition or target-ID change, both camera filter stages start from the new measurement and the integral starts from the held demand. No blind scan runs during a dropout.

The controller is PIDf, with a low-pass-filtered derivative. Its input is signed, low-pass-filtered line-of-sight error in degrees. Its output is an absolute turret demand in degrees from neutral. The integral removes steady bearing error when the target is reachable. Derivative filtering limits amplification of camera noise. Gains are in deg/deg, deg/(deg·s), and deg·s/deg for P, I, and D. Conditional integration limits windup and position bounds respect both servos. Two staggered first-order camera stages use the measured time between accepted frames. The offline MATLAB design supplies the fixed CAMERA_POLE_1_HZ and CAMERA_POLE_2_HZ values in Java.

The conversion is shaftTargetDeg = gearRatio × demandDeg and servoPosition = servoZero + servoSign × shaftTargetDeg / shaftDegPerPwm. The positional Axon closes its internal encoder loop. The FTC Servo API accepts a normalized position. It exposes the commanded position, with actual turret angle available separately through update(x, y, headingRad, measuredTurretDeg) if you have a calibrated external sensor.

State records loop time, battery voltage, raw and filtered bearing, Pedro odometry, and measured or modeled turret angle. Pedro pose and voltage are logged for evaluation. The bearing closes the control loop. Startup assumes neutral and the adapter commands neutral in its constructor. The gray-box estimator uses gear ratio, a backlash play state, and first-order servo lag. It integrates the lag exactly for the held input. With a varying underlying input, the held-input approximation is first order globally, O(h), with h the loop interval in seconds. The backward derivative used by the controller is also first order.

Run tests and simulation
From this directory with a JDK installed, run the hardware-independent tests.

mkdir -p build
javac -d build TurretConstants.java TurretAligner.java TurretAlignerTest.java
java -cp build org.firstinspires.ftc.teamcode.TurretTestCases
Keep turret_sim.m and tune_turret.m together and run turret_sim in MATLAB. The script fits the plant using a synthetic excitation by default. To design from bench data instead, load a MATLAB table named turretCalibration with the columns y, nextY, shaft, and direction and set p.h in settings() to its sample period. The sampled linear design assumes a fixed frame period, an unsaturated actuator, and an engaged backlash flank. It reports crossover, closed-loop bandwidth, gain and phase margins, and peak complementary sensitivity. The pole search checks local stability and runs the nonlinear step simulation with slack and travel limits. Copy the printed pole values into the Java constants after offline tuning. The script also checks the plant inverse and plots the step response, the sampled filter Bode response, and sensitivity curves.

Measurement-noise sensitivity is the small-signal ratio of turret angle amplitude to injected camera-noise amplitude, in deg/deg. Its magnitude is |T| = |L/(1+L)|. The script evaluates it from 0.1 Hz to below Nyquist and plots it alongside output-disturbance sensitivity |S| = |1/(1+L)|.
Peak jerk is max(abs(third forward difference of turret angle)) divided by the cube of sample period, in deg/s³. This is a sampled metric at the configured h.
For experimental accuracy, log the maximum absolute late error against an independent angle reference and check < 2 degrees.
For experimental precision, report the fraction of late samples within the configured error bin as a percentage. The script preserves < 95% within a bin** and asks in a comment whether **>= 95% / > 95% within-bin precision was intended. With a ±2° bin and maximum error <2°, 100% of those same samples will fall inside the bin, so the two literal criteria cannot both pass for that sample set. The bin width is configurable.
Fit the plant from measurements
Log independent turret angle before and after each command interval, the commanded servo shaft angle in calibrated degrees, and the direction of the engaged gear flank. Use a fixed interval h. Provide engaged moves in both directions at several command levels and omit the slack take-up interval by labeling it 0.

fit = tune_turret(angleBefore, angleAfter, shaftCommandDeg, engagedDirection, h);
The fit uses y[k+1] = a*y[k] + b*shaft[k] + c*direction[k] + d. It recovers the lag, gear ratio, half backlash width, and servo shaft neutral offset. Apply the shaft neutral offset to each servo's normalized zero through its sign and shaft degrees per unit of normalized position. Update the Java and MATLAB settings after calibration. The fit assumes the commanded shaft scale is already calibrated. Compare fit residuals and a separate trial at representative voltages.

The simulation inverse takes the current lag and backlash states plus the desired next noiseless turret angle. It inverts the held-input lag update algebraically and selects an engaged command or a canonical hold command. Multiple commands can produce the same hold. This inverse uses synthetic state, so it introduces no measurement noise. Feasible hardware commands still have to respect servo travel.