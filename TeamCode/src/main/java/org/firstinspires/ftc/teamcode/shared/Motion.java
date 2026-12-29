package org.firstinspires.ftc.teamcode.shared;

/**
 * How fast something is moving over the field: vx, vy in inches per second (same x and y as
 * Pose), and turn in radians per second (positive is turning left).
 * Also used as an order to the drivetrain: "go this fast, that way".
 */
public final class Motion {
    public static final Motion STOPPED = new Motion(0, 0, 0);

    public final double vx;
    public final double vy;
    public final double turn;

    public Motion(double vx, double vy, double turn) {
        this.vx = vx;
        this.vy = vy;
        this.turn = turn;
    }

    public double speed() {
        return Math.hypot(vx, vy);
    }
}
