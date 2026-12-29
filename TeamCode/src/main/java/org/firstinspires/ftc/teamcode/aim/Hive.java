package org.firstinspires.ftc.teamcode.aim;

import org.firstinspires.ftc.teamcode.shared.Alliance;
import org.firstinspires.ftc.teamcode.shared.HiveSide;

/**
 * Where the hole is that we shoot at. Sizes are from the BIOBUZZ manual, section 9.6.
 *
 * Each HIVE is a see-saw with a CELL on each end. We can only score in the CELL that is up,
 * and it only opens outward, toward its own end of the field. So when REAR is up we shoot from
 * the rear half (y above 0), and when AUDIENCE is up we shoot from the audience half (y below 0).
 *
 * The opening looks like the front of a little house, leaning back 30 degrees:
 *
 *            /\            <- 14 in to the peak
 *           /  \
 *          |    |          <- walls 7.61 in
 *          |____|          <- 20 in wide, bottom edge 53.5 in above the tiles
 *
 * We name a point on that leaning face with two numbers:
 *     right = inches from the middle, along the field's x axis
 *     up    = inches up the face from its bottom edge
 */
public final class Hive {
    public static final double GRAVITY = 386.09;          // inches per second, every second

    private static final double PIVOT_HEIGHT = 43.95;
    private static final double HIVE_X = 12.75;           // the two HIVE middles are 25.5 in apart
    private static final double ARM = 21.455;             // pivot to the open end, along the arm
    private static final double FLOOR_BELOW_ARM = 1.38;
    private static final double SIN = Math.sin(Math.toRadians(30));
    private static final double COS = Math.cos(Math.toRadians(30));

    public static final double HALF_WIDTH = 10.0;
    public static final double WALL_HEIGHT = 7.61;
    public static final double PEAK_HEIGHT = 14.0;

    /** Half the size of the metal frame on the floor. The robot must stay out of this box. */
    public static final double FRAME_HALF_X = 24.75;
    public static final double FRAME_HALF_Y = 19.5;
    /**
     * Centre of the field to the inside of a wall. The tiles are cut to fit, so it is about 141 in across, not 144.
     * Measure your own field: a robot that squares up on a wall believes this number.
     */
    public static double FIELD_HALF = 70.5;

    /** Middle of the opening's bottom edge. */
    public final double x, y, z;
    /** +1 when the opening faces the rear (+y), -1 when it faces the audience (-y). */
    public final double side;

    public Hive(Alliance alliance, HiveSide up) {
        side = up == HiveSide.REAR ? 1 : -1;
        x = alliance == Alliance.RED ? -HIVE_X : HIVE_X;
        y = side * (ARM * COS + FLOOR_BELOW_ARM * SIN);
        z = PIVOT_HEIGHT + ARM * SIN - FLOOR_BELOW_ARM * COS;
    }

    /** Field y, and height above the tiles, of a point this far up the face. */
    public double yAt(double up) { return y - side * SIN * up; }
    public double zAt(double up) { return z + COS * up; }

    /** How far a point is in front of the face. Outside is +, inside the CELL is -. */
    public double inFront(double py, double pz) {
        return side * COS * (py - y) + SIN * (pz - z);
    }

    /** How far up the face a point is, from the bottom edge. */
    public double upFace(double py, double pz) {
        return -side * SIN * (py - y) + COS * (pz - z);
    }

    /** For something moving: how fast it is leaving the front of the face (into the CELL is -). */
    public double speedOut(double vy, double vz) { return side * COS * vy + SIN * vz; }

    /** For something moving: how fast it is going up along the face. */
    public double speedUpFace(double vy, double vz) { return -side * SIN * vy + COS * vz; }

    /** True when this field position is on the side the opening faces. */
    public boolean facing(double fieldY) {
        return side * fieldY > 0;
    }

    /** The highest and lowest the ball's middle can cross and still fit, at this distance from the middle. */
    public static double lowestUp(double ballRadius) {
        return ballRadius;
    }

    public static double highestUp(double right, double ballRadius) {
        double rise = PEAK_HEIGHT - WALL_HEIGHT;
        double roof = WALL_HEIGHT + rise * (1 - Math.abs(right) / HALF_WIDTH);
        // The roof slopes, so the ball touches it a little sooner than one radius straight up.
        return roof - ballRadius * Math.hypot(HALF_WIDTH, rise) / HALF_WIDTH;
    }

    /** True when a ball crossing the face here goes in without touching an edge. */
    public static boolean fits(double right, double up, double ballRadius) {
        return Math.abs(right) <= HALF_WIDTH - ballRadius
                && up >= lowestUp(ballRadius)
                && up <= highestUp(right, ballRadius);
    }
}
