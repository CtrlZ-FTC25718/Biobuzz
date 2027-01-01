package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** The front and back intake motors, and the break beam sensor of each of the four ball slots. */
public class Intake {
    private static final int SLOTS = 4;

    private final DcMotor frontMotor;
    private final DcMotor backMotor;
    private final DigitalChannel[] beams = new DigitalChannel[SLOTS]; // Their state is false while a ball is in the slot

    private boolean frontOn;
    private boolean backOn;
    private boolean backingUp;
    private boolean clearing;
    private boolean rejectsWhenFull;
    private int frontDirection = 1; // 1 takes balls in, -1 pushes them out
    private int backDirection = 1;

    private int ballPattern = 0; // One bit per sensor that sees a ball
    private final ElapsedTime settleTimer = new ElapsedTime(); // Time since the pattern last changed
    private final ElapsedTime loadedTimer = new ElapsedTime(); // Time since no sensor saw a ball

    /** Sets up the motors and sensors. Does not move anything. */
    public Intake(HardwareMap map) {
        frontMotor = getMotor(map, "intakeMotorFront", DcMotorSimple.Direction.FORWARD);
        backMotor = getMotor(map, "intakeMotorBack", DcMotorSimple.Direction.REVERSE);
        for (int i = 0; i < SLOTS; i++) beams[i] = map.get(DigitalChannel.class, "breakBeam" + (i + 1));
        for (DigitalChannel beam : beams) beam.setMode(DigitalChannel.Mode.INPUT);
    }

    private static DcMotor getMotor(HardwareMap map, String name, DcMotorSimple.Direction direction) {
        DcMotor motor = map.get(DcMotor.class, name);
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return motor;
    }

    /** Call once per loop. Reads the sensors and runs the motors as set below. */
    public void update() {
        updateBallCount();
        boolean full = isFull() && frontOn && frontDirection > 0; // Full only stops it from taking in more
        boolean rejecting = full && rejectsWhenFull;
        double front = frontOn ? frontDirection : 0;
        if (full) front = rejecting ? -1 : 0;
        double back = backOn && !(rejecting && backDirection > 0) ? backDirection : 0;
        frontMotor.setPower(clearing ? -1 : front);
        backMotor.setPower(clearing || backingUp ? -1 : back);
    }

    /** Only reads the sensors. */
    public void updateBallCount() {
        int pattern = 0;
        for (int i = 0; i < SLOTS; i++) {
            if (!beams[i].getState()) pattern |= 1 << i;
        }
        if (pattern == 0) loadedTimer.reset();
        if (pattern != ballPattern) {
            ballPattern = pattern;
            settleTimer.reset();
        }
    }

    // ---- Motors. These take effect in update()

    /** Turns both motors on or off. */
    public void setOn(boolean on) {
        frontOn = on;
        backOn = on;
    }

    /** Turns only the front motor on or off. */
    public void setFrontOn(boolean on) {
        frontOn = on;
    }

    /** Turns only the back motor on or off. */
    public void setBackOn(boolean on) {
        backOn = on;
    }

    /** While true, the back motor pushes out, whatever else it is told. For a ball that is stuck in the feeder. */
    public void setBackingUp(boolean backingUp) {
        this.backingUp = backingUp;
    }

    /** While true, both motors push out, whatever else they are told. */
    public void setClearing(boolean clearing) {
        this.clearing = clearing;
    }

    /** Whether the front motor pushes balls out and the back one stops while it is told to take in, but is full. Else the front one stops. */
    public void setRejectsWhenFull(boolean rejects) {
        rejectsWhenFull = rejects;
    }

    /** Of both motors. @param direction 1 to take balls in, -1 to push them out */
    public void setDirection(int direction) {
        setFrontDirection(direction);
        setBackDirection(direction);
    }

    /** @param direction 1 to take balls in, -1 to push them out */
    public void setFrontDirection(int direction) {
        frontDirection = direction;
    }

    /** @param direction 1 to take balls in, -1 to push them out */
    public void setBackDirection(int direction) {
        backDirection = direction;
    }

    /** Whether the front motor is told to run. It still stands still while full. */
    public boolean isFrontOn() {
        return frontOn;
    }

    /** Whether the back motor is told to run. */
    public boolean isBackOn() {
        return backOn;
    }

    /** 1 takes balls in, -1 pushes them out. */
    public int getFrontDirection() {
        return frontDirection;
    }

    /** 1 takes balls in, -1 pushes them out. */
    public int getBackDirection() {
        return backDirection;
    }

    /** For telemetry: what the front motor is really told to do, below 0 when it is reversed. */
    public double getFrontMotorPower() {
        return frontMotor.getPower();
    }

    // ---- Balls, as of the last updateBallCount()

    /** How many sensors see a ball, 0 to 4. */
    public int getBallCount() {
        return Integer.bitCount(ballPattern);
    }

    /** Whether all four sensors see a ball. */
    public boolean isFull() {
        return getBallCount() == SLOTS;
    }

    /** Whether there was a ball for all of this time, so that a flicker of a sensor does not count. */
    public boolean hasBallsFor(double seconds) {
        return loadedTimer.seconds() > seconds;
    }

    /** @param slot 1 to 4 */
    public boolean hasBall(int slot) {
        return (ballPattern & (1 << (slot - 1))) != 0;
    }

    /** True once no sensor has changed for this long, so the balls are in place and the count is right. */
    public boolean isSettled(double seconds) {
        return settleTimer.seconds() > seconds;
    }

    /** Like hasBall(1), but reads the sensor again. */
    public boolean readSlot1() {
        return !beams[0].getState();
    }

    /** Shows the raw state of every sensor. False means that a ball is there. */
    public void testSensors(Telemetry telemetry) {
        for (int i = 0; i < SLOTS; i++) telemetry.addData("Beam " + (i + 1), beams[i].getState());
    }
}
