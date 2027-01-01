package org.firstinspires.ftc.teamcode.field;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.robot.Robot;

import java.util.ArrayList;
import java.util.List;

/**
 * Keeps the whole robot off the sides of the hive, while driving by hand and in the autos. Only motion toward a side is slowed
 * down, more the closer it is, so the robot can slide along it. When it turns next to one, it moves away as far as it needs to.
 * <p>
 * limit() goes through these steps:
 * <ol><li>findLimits(): how fast each point of the robot may move toward each side.</li>
 * <li>limitSpeed(): the speeds closest to the wanted ones within all limits.</li></ol>
 * <p>
 * Speeds are {forward, left, turn} in inches and radians per second. Places on the robot are inches forward and left of its
 * odometry center.
 */
public class HiveGuard {
    // Sides of the hive that no part of the robot may touch: x, first y, last y
    private static final double[][] HIVE_SIDES = {{48, 52, 92}, {96, 52, 92}};
    private static final double MARGIN = 1.5; // Inches kept free, as the position is never exact
    private static final double CORNER_MARGIN = 0; // More inches kept free around the ends of the sides
    private static final double SLOW_DOWN = 4; // Allowed speed toward a side, in in/s for each inch left
    private static final double MAX_BRAKING = 100; // in/s^2, limits the allowed speed farther away
    private static final double BRAKE_GAIN = 2; // How hard it brakes when it is faster than allowed
    private static final double SPEED_NOISE = 2; // in/s. It does not brake for less than this
    private static final double LOST_OVERLAP = 3; // The robot can't be this far into a side, so the position is wrong
    private static final double COMMAND_DELAY = 0.08; // Seconds until a command has an effect
    private static final double MAX_FORWARD = 69, MAX_STRAFE = 54, MAX_TURN = 6; // At full power

    private final Follower follower;
    private boolean slowing = false;

    // For the present limit()
    private double front; // Inches from the odometry center to the front of the robot
    private double[] wanted; // Speeds
    private double[] moving; // Speeds of the robot right now
    private final List<Limit> limits = new ArrayList<>();

    /** @param follower Tells where the robot is and how fast it moves */
    public HiveGuard(Follower follower) {
        this.follower = follower;
    }

    /** One limit: x * forward + y * left + perTurn * turn may be at most maxSpeed. */
    private static class Limit {
        double x, y; // Direction toward the hive
        double perTurn;
        double maxSpeed;
        double maxTurning; // perTurn * turn may also be at most this, which counts how fast the robot really moves away already
    }

    /** A line that reaches into the robot. */
    private static class Overlap {
        double depth;
        double x, y; // The shortest direction toward the line
        double atX, atY; // Where
    }

    /** Whether the last powers were changed to stay off the hive. */
    public boolean isSlowing() {
        return slowing;
    }

    /**
     * Drives with powers from -1 to 1. Forward, left and counterclockwise are positive.
     * @param front Inches from the odometry center to the front of the robot right now
     */
    public void drive(double forward, double strafe, double turn, double front) {
        double sum = Math.abs(forward) + Math.abs(strafe) + Math.abs(turn);
        if (sum > 1) { // The drivetrain does the same, but the real speeds are needed here
            forward /= sum;
            strafe /= sum;
            turn /= sum;
        }
        follower.manual(limit(new DrivePowers(forward, strafe, turn), front));
    }

    /**
     * @param powers What the robot should drive with. Together at most 1
     * @param front Inches from the odometry center to the front of the robot right now
     * @return The closest powers that do not touch the hive. The same object if nothing has to change
     */
    public DrivePowers limit(DrivePowers powers, double front) {
        this.front = front;
        wanted = new double[]{powers.forward() * MAX_FORWARD, powers.strafe() * MAX_STRAFE, powers.turn() * MAX_TURN};
        findLimits();
        double[] allowed = limitSpeed();
        slowing = allowed != wanted;
        if (!slowing) return powers;
        return new DrivePowers(allowed[0] / MAX_FORWARD, allowed[1] / MAX_STRAFE, allowed[2] / MAX_TURN);
    }

    // ---- Step 1: the limits

    private void findLimits() {
        limits.clear();
        Pose pose = follower.pose();
        Velocity speed = follower.velocity();
        // Where the robot will be when the command has an effect
        double heading = pose.heading() + speed.omega * COMMAND_DELAY;
        double x = pose.x() + speed.vx * COMMAND_DELAY, y = pose.y() + speed.vy * COMMAND_DELAY;
        if (!Double.isFinite(x + y + heading)) return;

        double cos = Math.cos(heading), sin = Math.sin(heading);
        moving = new double[]{speed.vx * cos + speed.vy * sin, speed.vy * cos - speed.vx * sin, speed.omega};
        for (double[] side : HIVE_SIDES) {
            double[][] ends = new double[2][]; // Both ends of the side as seen from the robot
            for (int i = 0; i < 2; i++) {
                double dx = side[0] - x, dy = side[i + 1] - y;
                ends[i] = new double[]{dx * cos + dy * sin, dy * cos - dx * sin};
            }
            addSide(ends);
        }
    }

    private void addSide(double[][] ends) {
        Overlap overlap = getOverlap(ends, front);
        if (overlap == null) {
            addSideEnds(ends);
            addRobotCorners(ends);
            return;
        }
        // Without the flower intake, as only that may really reach across the side
        Overlap body = getOverlap(ends, Robot.FRONT);
        boolean lost = body != null && body.depth >= LOST_OVERLAP; // Never holds the robot in place because of a wrong position
        if (!lost) addLimit(0, overlap.x, overlap.y, overlap.atX, overlap.atY);
    }

    // The closest points of the robot and a side always include a corner of the robot or an end of the side

    private void addSideEnds(double[][] ends) {
        for (double[] end : ends) {
            double robotX = Math.max(-Robot.BACK, Math.min(front, end[0]));
            double robotY = Math.max(-Robot.SIDE, Math.min(Robot.SIDE, end[1]));
            addGap(robotX, robotY, end[0], end[1], CORNER_MARGIN);
        }
    }

    private void addRobotCorners(double[][] ends) {
        double lengthX = ends[1][0] - ends[0][0], lengthY = ends[1][1] - ends[0][1];
        for (double robotX : new double[]{-Robot.BACK, front}) {
            for (double robotY : new double[]{-Robot.SIDE, Robot.SIDE}) {
                // How far along the side its closest point is, from 0 to 1
                double part = ((robotX - ends[0][0]) * lengthX + (robotY - ends[0][1]) * lengthY) / (lengthX * lengthX + lengthY * lengthY);
                part = Math.max(0, Math.min(1, part));
                addGap(robotX, robotY, ends[0][0] + part * lengthX, ends[0][1] + part * lengthY, 0);
            }
        }
    }

    /** Limits the motion of a point of the robot toward a point of the hive. */
    private void addGap(double robotX, double robotY, double hiveX, double hiveY, double extraMargin) {
        double gap = Math.hypot(hiveX - robotX, hiveY - robotY);
        if (gap <= 1e-6) return;
        addLimit(gap - extraMargin, (hiveX - robotX) / gap, (hiveY - robotY) / gap, robotX, robotY);
    }

    /** Limits how fast a point of the robot moves in the direction (x, y), where the hive is this far away. */
    private void addLimit(double gap, double x, double y, double robotX, double robotY) {
        double left = gap - MARGIN, perTurn = y * robotX - x * robotY;
        double maxSpeed = Math.min(SLOW_DOWN * left, Math.sqrt(2 * MAX_BRAKING * Math.max(0, left)));
        // Holds the margin while the driver pushes toward the hive, but never moves the robot by itself
        boolean pushing = x * wanted[0] + y * wanted[1] + perTurn * wanted[2] > 0;
        if (maxSpeed < 0 && !pushing) maxSpeed = 0;
        double tooFast = x * moving[0] + y * moving[1] + perTurn * moving[2] - maxSpeed;
        if (tooFast > SPEED_NOISE) maxSpeed -= BRAKE_GAIN * (tooFast - SPEED_NOISE); // Brakes actively
        if (maxSpeed > MAX_FORWARD + Math.abs(perTurn) * MAX_TURN) return; // Too far away to matter

        Limit limit = new Limit();
        limit.x = x;
        limit.y = y;
        limit.perTurn = perTurn;
        limit.maxSpeed = maxSpeed;
        limit.maxTurning = Math.max(0, maxSpeed - x * moving[0] - y * moving[1]);
        limits.add(limit);
    }

    /** @return How a line reaches into the robot, or null if it does not */
    private static Overlap getOverlap(double[][] ends, double front) {
        double lengthX = ends[1][0] - ends[0][0], lengthY = ends[1][1] - ends[0][1], length = Math.hypot(lengthX, lengthY);
        double[][] directions = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {lengthY / length, -lengthX / length}, {-lengthY / length, lengthX / length}};
        Overlap overlap = null;
        for (double[] n : directions) {
            double robotEdge = Math.max(-Robot.BACK * n[0], front * n[0]) + Robot.SIDE * Math.abs(n[1]);
            double lineEdge = Math.min(ends[0][0] * n[0] + ends[0][1] * n[1], ends[1][0] * n[0] + ends[1][1] * n[1]);
            double depth = robotEdge - lineEdge;
            if (depth <= 0) return null; // There is a gap in this direction
            if (overlap == null || depth < overlap.depth) {
                overlap = new Overlap();
                overlap.depth = depth;
                overlap.x = n[0];
                overlap.y = n[1];
            }
        }
        findMiddle(overlap, ends, front);
        return overlap;
    }

    /** Sets the place of the overlap to the middle of the part of the line that is inside the robot. */
    private static void findMiddle(Overlap overlap, double[][] ends, double front) {
        double lengthX = ends[1][0] - ends[0][0], lengthY = ends[1][1] - ends[0][1];
        double sumX = 0, sumY = 0;
        int count = 0;
        for (int i = 0; i <= 40; i++) {
            double x = ends[0][0] + lengthX * i / 40, y = ends[0][1] + lengthY * i / 40;
            boolean outside = x < -Robot.BACK || x > front || Math.abs(y) > Robot.SIDE;
            if (outside) continue;
            sumX += x;
            sumY += y;
            count++;
        }
        if (count == 0) return;
        overlap.atX = sumX / count;
        overlap.atY = sumY / count;
    }

    // ---- Step 2: the speeds within the limits

    /** @return The speeds closest to the wanted ones within the limits. The same array if nothing has to change */
    private double[] limitSpeed() {
        double turn = wanted[2];
        for (Limit limit : limits) {
            // Moving away takes longer than turning, so the turn only gets as fast as there is room for
            if (limit.perTurn * turn > limit.maxTurning) turn = limit.maxTurning / limit.perTurn;
        }
        if (turn == wanted[2] && isAllowed(wanted)) return wanted;

        double[] best = limitMove(wanted[2]); // Makes room for the whole turn
        if (best == null) best = limitTurn();
        if (best == null) return new double[3];
        if (Math.abs(turn) < Math.abs(best[2])) best[2] = turn;
        return best;
    }

    /** For when the robot can't move away fast enough. @return The speeds with the fastest turn that is possible, or null */
    private double[] limitTurn() {
        double[] best = limitMove(0);
        if (best == null) return null;
        double low = 0, high = 1; // Parts of the wanted turn
        for (int i = 0; i < 5; i++) {
            double middle = (low + high) / 2;
            double[] move = limitMove(wanted[2] * middle);
            if (move == null) {
                high = middle;
            } else {
                low = middle;
                best = move;
            }
        }
        return best;
    }

    /** @return The speeds with this turn that are closest to the wanted ones, or null if none are within the limits */
    private double[] limitMove(double turn) {
        // The closest one is the wanted one, or on one limit, or where two limits meet
        List<double[]> options = new ArrayList<>();
        options.add(new double[]{wanted[0], wanted[1], turn});
        for (int i = 0; i < limits.size(); i++) {
            options.add(moveOnto(limits.get(i), turn));
            for (int j = 0; j < i; j++) {
                double[] corner = getCorner(limits.get(i), limits.get(j), turn);
                if (corner != null) options.add(corner);
            }
        }

        double[] best = null;
        double bestChange = Double.POSITIVE_INFINITY;
        for (double[] option : options) {
            double change = Math.hypot(option[0] - wanted[0], option[1] - wanted[1]);
            if (change < bestChange && isPossible(option) && isAllowed(option)) {
                best = option;
                bestChange = change;
            }
        }
        return best;
    }

    private double[] moveOnto(Limit limit, double turn) {
        double over = limit.x * wanted[0] + limit.y * wanted[1] - (limit.maxSpeed - limit.perTurn * turn);
        return new double[]{wanted[0] - over * limit.x, wanted[1] - over * limit.y, turn};
    }

    /** @return Where two limits meet, or null if they are parallel */
    private static double[] getCorner(Limit a, Limit b, double turn) {
        double maxA = a.maxSpeed - a.perTurn * turn, maxB = b.maxSpeed - b.perTurn * turn;
        double cross = a.x * b.y - a.y * b.x;
        if (Math.abs(cross) < 1e-6) return null;
        return new double[]{(maxA * b.y - maxB * a.y) / cross, (a.x * maxB - b.x * maxA) / cross, turn};
    }

    /** Whether the motors are strong enough for these speeds together. */
    private static boolean isPossible(double[] speed) {
        return Math.abs(speed[0]) / MAX_FORWARD + Math.abs(speed[1]) / MAX_STRAFE + Math.abs(speed[2]) / MAX_TURN <= 1.001;
    }

    private boolean isAllowed(double[] speed) {
        for (Limit limit : limits) {
            if (limit.x * speed[0] + limit.y * speed[1] + limit.perTurn * speed[2] > limit.maxSpeed + 1e-6) return false;
        }
        return true;
    }
}
