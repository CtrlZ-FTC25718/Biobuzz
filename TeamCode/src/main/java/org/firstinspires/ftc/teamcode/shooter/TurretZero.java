package org.firstinspires.ftc.teamcode.shooter;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;

/**
 * Finds out where the turret really points, with the switch at its clip angle:
 * <ol><li>LOOK_FIRST: the camera gets a moment to find the position of the robot from where the turret points.</li>
 * <li>FIND_SWITCH: turns the turret counterclockwise until the switch turns on, and corrects the angle. It is slow only
 *    near the switch.</li>
 * <li>TURN_BACK: Robot turns it to the back again.</li></ol>
 * If the switch does not turn on where it should, the turret turns back and keeps the angle that it had. Angles are in degrees
 * from the front, counterclockwise and not wrapped, so the back is -180.
 */
public class TurretZero {
    private enum Step { OFF, LOOK_FIRST, FIND_SWITCH, TURN_BACK }

    // The switch turns on 3 degrees past the clip angle (90) when the turret comes counterclockwise. It turns off at another
    // angle, so only turning on counts.
    static final double SWITCH_ANGLE = 93;
    // Per second. It is slow near the switch, as that is only read once per loop, and fast before. LEAD is the most that the
    // reference is ahead of the turret, which limits the power.
    private static final double FAST_SPEED = 120, SLOW_SPEED = 20;
    private static final double FAST_LEAD = 30, SLOW_LEAD = 15;
    private static final double MAX_ERROR = 15; // The turret can't be off by more at the start, so then something is wrong
    private static final double SLOW_FROM = SWITCH_ANGLE - MAX_ERROR - 10; // It slides about this much farther after braking
    private static final double STUCK_ANGLE = 3, STUCK_SECONDS = 2; // It gives up after moving less than this for so long
    private static final double TURN_BACK_SECONDS = 3; // At most
    // The camera gets this long to see tags, and then this long to measure the position
    private static final double LOOK_SECONDS = 0.5, MEASURE_SECONDS = 2;

    private final Shooter shooter;
    private final DigitalChannel limitSwitch; // Null if it is not in the robot configuration. Its state is false near the magnet
    private Step step = Step.OFF;
    private String status = "not zeroed";
    private boolean zeroed = false;
    private double correction = 0;
    private double reference;
    private boolean slow; // Whether it is near the switch
    private double lastMovedAngle; // When lastMovedTimer was reset
    private final ElapsedTime lastMovedTimer = new ElapsedTime();
    private final ElapsedTime timer = new ElapsedTime(); // Time since the step started, or since the last loop in FIND_SWITCH

    /** Works without the switch in the configuration, but then never zeroes. */
    public TurretZero(HardwareMap hardwareMap, Shooter shooter) {
        this.shooter = shooter;
        limitSwitch = hardwareMap.tryGet(DigitalChannel.class, "turretLimitSwitch");
        if (limitSwitch != null) limitSwitch.setMode(DigitalChannel.Mode.INPUT);
    }

    /** Starts with the first step. The turret must point about to the back. */
    public void start() {
        if (limitSwitch == null) {
            status = "NOT ZEROED: no turretLimitSwitch in the configuration";
        } else if (isSwitchOn()) {
            status = "NOT ZEROED: the switch was already on";
        } else {
            status = "LOOKING FOR TAGS FIRST, can't shoot yet";
            setStep(Step.LOOK_FIRST);
        }
    }

    /**
     * Call once per loop.
     * @param positionKnown Whether the camera does not have to look first
     * @param measuring Whether the camera sees tags, but needs more time
     * @return Whether it moved the turret itself in this loop. If isTurningBack() is then true, it has just finished
     */
    public boolean update(boolean positionKnown, boolean measuring) {
        if (step == Step.LOOK_FIRST && (positionKnown || timer.seconds() > (measuring ? MEASURE_SECONDS : LOOK_SECONDS))) {
            startFindingSwitch();
        }
        if (step == Step.FIND_SWITCH) {
            findSwitch();
            return true;
        }
        if (step == Step.TURN_BACK && isBack()) step = Step.OFF;
        return false;
    }

    private void startFindingSwitch() {
        status = "TURNING TO THE SWITCH, can't shoot yet";
        setStep(Step.FIND_SWITCH);
        reference = getAngle();
        slow = false;
        lastMovedAngle = reference;
        lastMovedTimer.reset();
    }

    private void findSwitch() {
        boolean switchOn = isSwitchOn(); // Read right before the angle
        shooter.updateState();
        double angle = getAngle();
        double error = SWITCH_ANGLE - angle;
        if (switchOn && Math.abs(error) <= MAX_ERROR) {
            shooter.correctState(Math.toRadians(SWITCH_ANGLE));
            zeroed = true;
            correction = error;
            finish(String.format(Locale.US, "zeroed, was off by %.1f deg", error));
        } else if (switchOn) {
            finish(String.format(Locale.US, "NOT ZEROED: the switch turned on at %.0f deg", angle));
        } else if (error < -MAX_ERROR) { // Any farther could pull on the wires
            finish("NOT ZEROED: the switch did not turn on");
        } else if (isStuck(angle)) {
            finish("NOT ZEROED: the turret did not move");
        } else {
            // The reference moves at a constant speed, as a constant power is either too weak or much too fast
            if (!slow && angle > SLOW_FROM) {
                slow = true;
                reference = angle; // Brakes
            }
            double change = (slow ? SLOW_SPEED : FAST_SPEED) * Math.min(timer.seconds(), 0.1);
            timer.reset();
            reference = Math.min(reference + change, angle + (slow ? SLOW_LEAD : FAST_LEAD));
            shooter.turnTo(Math.toRadians(reference));
        }
    }

    private void finish(String result) {
        shooter.setCommand(0);
        status = result;
        setStep(Step.TURN_BACK);
    }

    private boolean isBack() {
        return Math.abs(shooter.getDegreesFromBack()) < 5 || timer.seconds() > TURN_BACK_SECONDS;
    }

    private boolean isStuck(double angle) {
        if (Math.abs(angle - lastMovedAngle) > STUCK_ANGLE) {
            lastMovedAngle = angle;
            lastMovedTimer.reset();
        }
        return lastMovedTimer.seconds() > STUCK_SECONDS;
    }

    private void setStep(Step newStep) {
        step = newStep;
        timer.reset();
    }

    private double getAngle() {
        return Math.toDegrees(shooter.getState());
    }

    // ---- Questions

    /** Whether it is still at work, so the turret does not aim. */
    public boolean isRunning() {
        return step != Step.OFF;
    }

    /** Whether it is done with the switch and the turret goes to the back. */
    public boolean isTurningBack() {
        return step == Step.TURN_BACK;
    }

    /** Whether the turret turns, so the camera can't measure the position. */
    public boolean isTurning() {
        return step == Step.FIND_SWITCH || step == Step.TURN_BACK;
    }

    /** Whether the switch has corrected the angle. */
    public boolean isZeroed() {
        return zeroed;
    }

    /** By how much it corrected the angle, in degrees. */
    public double getCorrection() {
        return correction;
    }

    /** False without the switch in the robot configuration. It is never on with the turret at the back. */
    public boolean isSwitchOn() {
        return limitSwitch != null && !limitSwitch.getState();
    }

    /** For telemetry: what it does, or how it ended. */
    public String getStatus() {
        return status;
    }
}
