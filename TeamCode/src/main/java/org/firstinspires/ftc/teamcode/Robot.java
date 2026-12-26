package org.firstinspires.teamcode;

public class Robot {

    // Package-Protected Visibility for the following fields
    final Intake intake;
    final Shooter shooter;
    final Follower follower;

    private final HardwareMap hardwareMap;

    public Robot(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
    }



}