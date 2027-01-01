package org.firstinspires.ftc.teamcode.shooter;

import java.util.Locale;

/**
 * Keeps the turret from turning past its clip angle even if its encoder is wrong, with the limit switch there. While the switch is
 * on at the counterclockwise end, the turret can only turn back. If the encoder says that it is somewhere else then, the angle is
 * corrected. The clockwise end is almost a full turn away, at the same switch. The switch is normally on near that end, so it
 * only stops the turret there if that comes too early.
 */
public class ClipGuard {
    // Degrees from the front, counterclockwise and not wrapped, like the angle of the turret
    private static final double MAX_ERROR = 45; // Reads the switch only this close to the ends, as a larger error is not plausible
    private static final double HIGH_END = TurretZero.SWITCH_ANGLE;
    private static final double LOW_END = -245; // Below this the switch may be on
    private static final double MIN_ERROR = 5; // Smaller ones are only from the time between two readings

    private final Shooter shooter;
    private final TurretZero turretZero;
    private boolean watching = false; // In the last loop
    private boolean broken = false; // Already on when the turret comes near an end, so it does not tell anything
    private int loopsOn = 0; // Loops in a row with the switch on
    private double onAngle; // Where it turned on
    private double correction = 0;
    private String status = "";

    /** @param turretZero Has the switch */
    public ClipGuard(Shooter shooter, TurretZero turretZero) {
        this.shooter = shooter;
        this.turretZero = turretZero;
    }

    /**
     * Call once per loop, before the turret is moved, but not while {@link TurretZero} turns it.
     * @return Whether it has just found that the angle of the turret was wrong
     */
    public boolean update() {
        double angle = Math.toDegrees(shooter.getState());
        boolean highEnd = angle > HIGH_END - MAX_ERROR;
        boolean lowEnd = angle < LOW_END + MAX_ERROR;
        if (!highEnd && !lowEnd) {
            release();
            return false;
        }
        boolean isOn = turretZero.isSwitchOn();
        broken = isOn && (broken || !watching);
        watching = true;
        if (!isOn || broken) {
            loopsOn = 0;
            shooter.setBlocked(false, false);
            return false;
        }
        if (loopsOn++ == 0) onAngle = angle;
        boolean tooEarly = highEnd || angle > LOW_END;
        shooter.setBlocked(highEnd, !highEnd && tooEarly);
        if (loopsOn != 2 || !tooEarly) return false; // One reading alone could be a disturbance

        double error = HIGH_END - onAngle;
        if (highEnd && Math.abs(error) < MIN_ERROR) return false;
        if (highEnd) {
            correction = error;
            shooter.correctState(Math.toRadians(angle + error));
            status = String.format(Locale.US, "TURRET ANGLE WAS OFF by %.0f deg, corrected at the limit switch", error);
        } else {
            correction = 0;
            status = String.format(Locale.US, "TURRET ANGLE IS WRONG: the limit switch is on at %.0f deg", onAngle);
        }
        return true;
    }

    /** Lets the turret turn both ways, for while {@link TurretZero} turns it. */
    public void release() {
        watching = false;
        loopsOn = 0;
        shooter.setBlocked(false, false);
    }

    /** By how much it corrected the angle when update() last returned true, in degrees. */
    public double getCorrection() {
        return correction;
    }

    /** For telemetry: the last thing that was wrong, or empty. */
    public String getStatus() {
        return status;
    }
}
