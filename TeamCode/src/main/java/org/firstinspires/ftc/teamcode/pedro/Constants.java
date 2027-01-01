package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/** The tuned values of this robot for Pedro Pathing: drivetrain, odometry and path following. */
public class Constants {
    /** Makes the follower for an OpMode, which drives the robot and knows where it is. */
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new BufferedMecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    /** Names and directions of the drive motors. */
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.frontRightName.set("rightFront");
        c.backLeftName.set("leftRear");
        c.backRightName.set("rightRear");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        // Enable manual brake mode - added to the autotuned config
        c.manualBrakeMode.set(true);
    });

    /** Where the odometry pods are, and which way they count. */
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(3.75);
        c.yPodOffset.set(3.5);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });


    /** Gains and limits of the path follower, from the tuning OpModes. */
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.41045316001856474);
                Controller secondaryTranslationalForward = Controller.proportional(0.15165147511643243);
                Controller primaryTranslationalLateral = Controller.proportional(0.8213291602439448);
                Controller secondaryTranslationalLateral = Controller.proportional(0.30345917839078473);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.015610649815086369));
                c.brake.set(Controller.proportionalFeedforward(0.013269052342823414));

                c.headingFeedback.set(Controller.proportional(7.282500140555604));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05422340285496435, 0.0062998209736351285));

                c.linearBrakeCoefficients.set(Matrix.diag(0.07800908165796726, 0.05080650889536458));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0017457329182345976, 0.0018004878094147149));

                c.maxAchievableForwardVelocity.set(69.0299370575549);
                c.maxAchievableStrafeVelocity.set(54.142638628464944);
                c.naturalForwardDeceleration.set(34.58255835616653);
                c.naturalStrafeDeceleration.set(80.91309462025524);
            }
    );
}