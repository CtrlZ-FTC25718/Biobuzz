package org.firstinspires.teamcode;

public class Robot {

    // Subsystems
    // Package-Protected Visibility for the following fields
    final Intake intake;
    final Shooter shooter;
    final GameStatus situation;
    final Follower follower; 

    // State Variables
    private GameState gameState;

    // Geometric Variables
    private static final PoseFactory poseFactory = PoseFactory.degrees();
    private static final Pose startPose = poseFactory.of(0, 0, -90);


    private final HardwareMap hardwareMap;

    public Robot(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;

    }

    // "Front End"
    public void shoot() {

    }

    public void intake() {

    }

    public void init() {

    }

    public void update() {

    }


    // "Back End"
    

    private void updateGameState() {

    }
    



}