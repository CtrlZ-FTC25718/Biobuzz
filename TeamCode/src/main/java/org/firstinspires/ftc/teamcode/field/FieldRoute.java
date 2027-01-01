package org.firstinspires.ftc.teamcode.field;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.robot.Robot;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/** Makes paths from anywhere on the field that go around the hive frame. Other robots are not avoided. */
public class FieldRoute {
    // Hive frame on the floor, in inches
    private static final double X1 = 47.3, X2 = 96.7, Y1 = 52.5, Y2 = 91.5;
    private static final double TOO_CLOSE = 8; // Closer to the frame than this, the robot is under the hive

    /** In front of each flower and facing it, about 10 in before touching it. */
    private static final Pose[] FLOWERS = {
            pose(118, 96, 0), pose(96, 26, -90), pose(26, 48, 180), pose(48, 118, 90)
    };

    /** The place in front of the nearest flower, facing it. */
    public static Pose nearestFlower(Pose from) {
        Pose nearest = FLOWERS[0];
        for (Pose flower : FLOWERS) {
            if (Field.getDistance(from, flower) < Field.getDistance(from, nearest)) nearest = flower;
        }
        return nearest;
    }

    /**
     * @param front Inches from the robot's center to its front, with the flower intake if it is down
     * @return The path, or null if there is none because the robot is under the hive
     */
    public static Path to(Pose from, Pose target, double front) {
        double margin = Math.hypot(front, Robot.SIDE) + 1.2; // To the farthest corner of the robot, so it can turn freely
        Pose start = exit(from, margin);
        if (start == null) return null;
        List<Pose> way = findWay(start, target, margin);
        if (way == null) return null;
        return makePath(from, way, getLength(way, margin));
    }

    /** @return The shortest clear way around no, one or two corners of the frame, or null if there is none */
    private static List<Pose> findWay(Pose start, Pose target, double margin) {
        double around = margin + 4; // More than margin, because fast turns swing wide
        Pose[] corners = {new Pose(X1 - around, Y1 - around, 0), new Pose(X2 + around, Y1 - around, 0),
                new Pose(X1 - around, Y2 + around, 0), new Pose(X2 + around, Y2 + around, 0)};
        List<List<Pose>> ways = new ArrayList<>();
        ways.add(Arrays.asList(start, target));
        for (Pose first : corners) {
            ways.add(Arrays.asList(start, first, target));
            for (Pose second : corners) {
                if (second != first) ways.add(Arrays.asList(start, first, second, target));
            }
        }

        List<Pose> best = null;
        double bestLength = Double.POSITIVE_INFINITY;
        for (List<Pose> way : ways) {
            double length = getLength(way, margin);
            if (length < bestLength) {
                bestLength = length;
                best = way;
            }
        }
        return best;
    }

    /** @return Inches, or infinity if the way is not clear */
    private static double getLength(List<Pose> way, double margin) {
        double length = 0;
        for (int i = 1; i < way.size(); i++) {
            if (!isClear(way.get(i - 1), way.get(i), margin)) return Double.POSITIVE_INFINITY;
            length += Field.getDistance(way.get(i - 1), way.get(i));
        }
        return length;
    }

    /** Turns evenly along the way, the short way round. Set for each leg, because Path.linear() over several legs jumps. */
    private static Path makePath(Pose from, List<Pose> way, double wayLength) {
        Pose start = way.get(0), target = way.get(way.size() - 1);
        double turn = Field.wrap(target.heading() - from.heading());
        double heading = from.heading();
        List<Path> legs = new ArrayList<>();
        if (Field.getDistance(from, start) > 0.5) legs.add(line(from, start).constant(from));
        for (int i = 1; i < way.size(); i++) {
            double length = Field.getDistance(way.get(i - 1), way.get(i));
            if (length < 0.01) continue;
            double nextHeading = heading + turn * length / wayLength;
            legs.add(line(way.get(i - 1), way.get(i)).linear(heading, nextHeading));
            heading = nextHeading;
        }
        if (legs.isEmpty()) return line(from, target).constant(target);
        return path(legs.toArray(new Path[0]));
    }

    /** Where the robot can start turning. Straight back if it is in a flower, straight away from the hive if beside it. */
    private static Pose exit(Pose from, double margin) {
        for (Pose flower : FLOWERS) {
            double dx = from.x() - flower.x(), dy = from.y() - flower.y();
            double cos = Math.cos(flower.heading()), sin = Math.sin(flower.heading());
            double ahead = dx * cos + dy * sin, side = dy * cos - dx * sin;
            if (ahead > 0 && Math.abs(side) < 8) {
                return new Pose(from.x() - ahead * cos, from.y() - ahead * sin, from.heading());
            }
        }
        double dx = from.x() - Math.max(X1, Math.min(X2, from.x()));
        double dy = from.y() - Math.max(Y1, Math.min(Y2, from.y()));
        double gap = Math.hypot(dx, dy);
        if (!(gap >= TOO_CLOSE)) return null; // Also for an invalid pose
        double move = Math.max(0, margin + 0.1 - gap) / gap;
        return new Pose(from.x() + dx * move, from.y() + dy * move, from.heading());
    }

    /** Whether the straight way between two places stays margin away from the frame. */
    private static boolean isClear(Pose a, Pose b, double margin) {
        double[] from = {a.x(), a.y()}, move = {b.x() - a.x(), b.y() - a.y()};
        double[] low = {X1 - margin, Y1 - margin}, high = {X2 + margin, Y2 + margin};
        double enter = 0, leave = 1; // The part of the way that is inside, as fractions of it
        for (int i = 0; i < 2; i++) {
            if (Math.abs(move[i]) < 1e-9) {
                if (from[i] <= low[i] || from[i] >= high[i]) return true;
                continue;
            }
            double t1 = (low[i] - from[i]) / move[i], t2 = (high[i] - from[i]) / move[i];
            enter = Math.max(enter, Math.min(t1, t2));
            leave = Math.min(leave, Math.max(t1, t2));
        }
        return enter >= leave;
    }

    private static Pose pose(double x, double y, double degrees) {
        return new Pose(x, y, Math.toRadians(degrees));
    }
}
