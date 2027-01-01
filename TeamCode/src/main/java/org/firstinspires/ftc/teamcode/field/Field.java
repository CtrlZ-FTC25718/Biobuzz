package org.firstinspires.ftc.teamcode.field;

import com.pedropathing.math.Pose;

/** Places on the field in inches from its south west corner, and the distances and angles between them. */
public final class Field {
    /** Length of each side. */
    public static final double SIZE = 144;
    /** The middle, both from west to east and from south to north. */
    public static final double CENTER = SIZE / 2;
    /** The hives turn around this line, so it divides north and south. */
    public static final double HIVE_Y = CENTER;

    // Where the turret aims and the camera looks. The real middles of the hives are at 59.25 and 84.75, see TagLocalizer
    private static final double RED_HIVE_X = 60, BLUE_HIVE_X = 84;

    private Field() {
    }

    /** x of the hive that the turret aims at and the camera looks for. */
    public static double getHiveX(boolean red) {
        return red ? RED_HIVE_X : BLUE_HIVE_X;
    }

    /** In inches. Does not look at the headings. */
    public static double getDistance(Pose a, Pose b) {
        return Math.hypot(a.x() - b.x(), a.y() - b.y());
    }

    /** The same angle from -180 to 180 degrees, in radians. */
    public static double wrap(double angle) {
        return Math.IEEEremainder(angle, 2 * Math.PI);
    }
}
