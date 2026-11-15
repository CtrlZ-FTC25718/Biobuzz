package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


@TeleOp(name = "Simple Opmode New")
public class SimpleOpModeNew extends OpMode {
    //private Follower follower;
    //private Intake intake;
    private Shooter shooter;

    /**
     * This method is call once when init is played, it initializes the follower
     **/
    @Override
    public void init() {
        // Set Starting Pose
//
//        follower = Constants.create(hardwareMap);
//        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);

    }

    /**
     * This method is called continuously after Init while waiting to be started.
     **/
    @Override
    public void init_loop() {

    }


    /**
     * This method is called once at the start of the OpMode.
     **/
    @Override
    public void start() {

        shooter.setShooterState(false);
        //intake.setIntakeState(false);

    }

    /**
     * This is the main loop of the opmode and runs continuously after play
     **/
    @Override
    public void loop() {
        //Call this once per loop
//        follower.manual(
//                -gamepad1.left_stick_y,
//                gamepad1.left_stick_x,
//                gamepad1.right_stick_x
//        );

        //Start shooter
        if (gamepad1.leftBumperWasPressed()) {

            shooter.setShooterState(true);
        }
        shooter.update();

        // Start Intake
//        if (gamepad1.rightBumperWasPressed()) {
//            intake.setDirection(1);
//            intake.setIntakeState(true);
//
//        }

        //Stop shooter
        if (gamepad1.left_trigger_pressed) {
            shooter.stop();

        }
        shooter.update();

        //Stop Intake
//        if (gamepad1.right_trigger_pressed) {
//            intake.setIntakeState(false);
//
//        }

        //horizontal movement of right joystick: right=positive, left=negative


        //Move Turret
        //double turretInput = gamepad1.right_stick_x;
        //shooter.moveTurret(turretInput);
        if(gamepad1.dpad_right){
            shooter.moveTurret(1);
        }
        if(gamepad1.dpad_left){
            shooter.moveTurret(-1);
        }


//        if (gamepad1.aWasPressed()){
//            intake.setDirection(-1);
//            intake.setIntakeState(true);
//        }

        //Move Hood
        if(gamepad1.dpad_up){
            shooter.moveHood(1);
        }
        if(gamepad1.dpad_down){
            shooter.moveHood(-1);
        }

        // Update all subsystems
        shooter.update();
//        intake.update();
//        follower.update();
    }

    //runs once tele stops
//    public void stop(){
//        shooter.setShooterState(false);
//        shooter.update();
//    }
}
