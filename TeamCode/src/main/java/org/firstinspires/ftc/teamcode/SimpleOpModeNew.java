//package org.firstinspires.ftc.teamcode;
//
//import com.qualcomm.robotcore.eventloop.opmode.Disabled;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.hardware.limelightvision.LLResult;
//import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
//
///**
// * TeleOp with automatic Limelight AprilTag alignment.
// * @author Ariel Fu
// * @version 2.1
// */
//@TeleOp(name = "Simple Opmode New")
//@Disabled
//public class SimpleOpModeNew extends OpMode {
//    // private Follower follower;
//    // private Intake intake;
//    private Shooter_Old shooterOld;
//    private FtcTurret turret;
//
//    /**
//     * Runs once when Init is pressed. Set a starting pose here if a follower is enabled.
//     */
//    // follower = Constants.create(hardwareMap);
//    // intake = new Intake(hardwareMap);
//    @Override
//    public void init() {
//        shooterOld = new Shooter_Old(hardwareMap);
//        turret = new FtcTurret(hardwareMap);
//    }
//
//    /** Runs once when Play is pressed. */
//    // intake.setIntakeState(false);
//    @Override
//    public void start() {
//        shooterOld.setShooterState(false);
//    }
//
//    /**
//     * Runs continuously after Play. Update active subsystems once per loop.
//     * The turret automatically centers the selected AprilTag.
//     */
//    @Override
//    public void loop() {
//        updateShooter();
//
//        TurretAligner.State aim =
//                turret.update(
//                        Double.NaN,
//                        Double.NaN,
//                        Double.NaN);
//        telemetry.addData("NewFrame", turret.debugNewFrame());
//        telemetry.addData(
//                "Turret mode",
//                aim.tracking ? "Tracking" : "Holding");
//
//        telemetry.addData(
//                "AprilTag ID",
//                aim.tagId);
//
//        telemetry.addData(
//                "Bearing (deg)",
//                "%.2f",
//                aim.filteredBearingDeg);
//
//        // -----------------------------
//        // LIMELIGHT DEBUG TELEMETRY
//        // -----------------------------
//
//        LLResult result = turret.debugLatestResult();
//
//        telemetry.addData(
//                "Result Null",
//                result == null);
//
//        if (result != null) {
//
//            telemetry.addData(
//                    "Valid",
//                    result.isValid());
//
//            telemetry.addData(
//                    "Pipeline",
//                    result.getPipelineIndex());
//
//            telemetry.addData(
//                    "Timestamp",
//                    result.getTimestamp());
//
//            telemetry.addData(
//                    "Last Frame Timestamp",
//                    turret.debugLastFrameTimestamp());
//
//            telemetry.addData(
//                    "ControlHub TS",
//                    result.getControlHubTimeStampNanos());
//
//            telemetry.addData(
//                    "Fiducial Count",
//                    result.getFiducialResults().size());
//
//            int i = 0;
//            for (FiducialResult fiducial : result.getFiducialResults()) {
//
//                telemetry.addData(
//                        "Tag[" + i + "] ID",
//                        fiducial.getFiducialId());
//
//                telemetry.addData(
//                        "Tag[" + i + "] TX",
//                        fiducial.getTargetXDegrees());
//
//                i++;
//            }
//        }
//
//        telemetry.update();
//    }
//
//    /** Left bumper starts the shooter. Left trigger stops it. */
//    private void updateShooter() {
//        if (gamepad1.leftBumperWasPressed()) shooterOld.setShooterState(true);
//        if (gamepad1.left_trigger_pressed) shooterOld.setShooterState(false);
//        shooterOld.update();
//    }
//
//    /*
//     * Optional controls from the original loop.
//     *
//     * Call once per loop when the follower is enabled:
//     * follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x,
//     *         -gamepad1.right_stick_x);
//     *
//     * Start and stop intake:
//     * if (gamepad1.rightBumperWasPressed()) {
//     *     intake.setDirection(1);
//     *     intake.setIntakeState(true);
//     * }
//     * if (gamepad1.right_trigger_pressed) {
//     *     intake.setIntakeState(false);
//     * }
//     *
//     * The right joystick's horizontal movement is right-positive and left-negative.
//     * The former joystick turret control used gamepad1.right_stick_x.
//     * The former A-button control called shooter.setShooterState(true).
//     *
//     * Move hood:
//     * if (gamepad1.dpad_up) shooter.moveHood(1);
//     * if (gamepad1.dpad_down) shooter.moveHood(-1);
//     *
//     * Update the optional subsystems:
//     * intake.update();
//     * follower.update();
//     */
//
//    /** Runs once when TeleOp stops. */
//    @Override
//    public void stop() {
//        try {
//            if (shooterOld != null) shooterOld.stop();
//        } finally {
//            if (turret != null) turret.close();
//        }
//    }
//}