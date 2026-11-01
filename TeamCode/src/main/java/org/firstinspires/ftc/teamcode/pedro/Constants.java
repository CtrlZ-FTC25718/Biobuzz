package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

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
      //  c.manualBrakeMode.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-3.6);
        c.yPodOffset.set(-3.8);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // This still needs tuning - Just using default values to test
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
//                Controller primaryTranslationalForward = Controller.proportional(0);//0.446557214280181
                Controller primaryTranslationalForward = Controller.pid(0.5565, 0, 0.004465);
//                Controller secondaryTranslationalForward = Controller.proportional(0);//0.12804363049721412
                Controller secondaryTranslationalForward = Controller.pid(0.1475, 0, 0);//0.12804363049721412
                Controller primaryTranslationalLateral = Controller.proportional(0.4908235385045469);//0.4908235385045469
                Controller secondaryTranslationalLateral = Controller.proportional(0.18134618243093797);//0.18134618243093797

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.014278995140840321));
                c.brake.set(Controller.proportionalFeedforward(0.012137145869714273));

                c.headingFeedback.set(Controller.proportional(5.545174754186899));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04630143471577577, 0.007310267113281767));

                c.linearBrakeCoefficients.set(Matrix.diag(0.125063375385603, 0.08124465153284735));
                c.quadraticBrakeCoefficients.set(Matrix.diag(4.5136808858482524E-4, 0.0010570032337021155));

                c.maxAchievableForwardVelocity.set(72.53314755653128);
                c.maxAchievableStrafeVelocity.set(57.233856876059214);
                c.naturalForwardDeceleration.set(37.47367238228767);
                c.naturalStrafeDeceleration.set(67.75129674173745);
            }
    );
}