package org.firstinspires.ftc.teamcode.shared;

/**
 * Where something is on the field: x, y in inches, heading in radians.
 *
 * Stand in the audience. The middle of the field is (0, 0). x goes to your right (toward the
 * blue wall). y goes away from you. Heading 0 points along +x, and turning left makes it bigger,
 * so 90 degrees points straight away from the audience.
 */
public final class Pose {
    public final double x;
    public final double y;
    public final double heading;

    public Pose(double x, double y, double heading) {
        this.x = x;
        this.y = y;
        this.heading = heading;
    }

    /** Same thing, but with the heading typed in degrees, which is easier to read. */
    public static Pose degrees(double x, double y, double headingDegrees) {
        return new Pose(x, y, Math.toRadians(headingDegrees));
    }

    public double distanceTo(Pose other) {
        return Math.hypot(other.x - x, other.y - y);
    }

    /**
     * The matching spot for the other alliance. The BIOBUZZ field is the same after a half turn,
     * so we write every spot for red and turn it around for blue.
     */
    public Pose halfTurn() {
        return new Pose(-x, -y, wrap(heading + Math.PI));
    }

    /** Puts an angle between -180 and +180 degrees (in radians), so 350 becomes -10. */
    public static double wrap(double radians) {
        double a = radians % (2 * Math.PI);
        if (a > Math.PI) a -= 2 * Math.PI;
        if (a <= -Math.PI) a += 2 * Math.PI;
        return a;
    }

    @Override
    public String toString() {
        return String.format(java.util.Locale.US, "(%.1f, %.1f, %.0f deg)", x, y, Math.toDegrees(heading));
    }
}
