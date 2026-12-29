package org.firstinspires.ftc.teamcode.aim;

import org.firstinspires.ftc.teamcode.shared.Alliance;
import org.firstinspires.ftc.teamcode.shared.HiveSide;

import java.util.ArrayList;
import java.util.List;

/**
 * The answer sheet: "from this far away, spin the wheel this fast."
 *
 * There are two ways to make one:
 *   fromPhysics()  flies thousands of pretend balls with the numbers in AimSettings. Takes a moment, so do it in init.
 *   byHand()       uses distances and wheel speeds you found by shooting. No physics at all. This is the fallback.
 *
 * "Distance" is level distance in inches from where the ball leaves the shooter to the spot we aim at in the opening.
 */
public class ShotTable {

    /** One line of the answer sheet. */
    public static class Row {
        public double distance;
        /** Wheel speed that sends the ball to the aim point. */
        public double rpm;
        /** The slowest and fastest wheel speeds that still go in from here, if everything else is perfect. */
        public double rpmLow, rpmHigh;
        /** Seconds in the air. */
        public double time;
        /** Upward launch angle. Only changes with distance if the robot has a moving hood. */
        public double launchAngle;
    }

    private final List<Row> rows = new ArrayList<>();
    /** True when this table came from physics, so the aimer may test-fly shots. */
    public final boolean physics;

    private ShotTable(boolean physics) {
        this.physics = physics;
    }

    public List<Row> rows() { return rows; }
    public boolean isEmpty() { return rows.isEmpty(); }
    public double nearest() { return rows.get(0).distance; }
    public double farthest() { return rows.get(rows.size() - 1).distance; }
    public boolean covers(double distance) {
        return !rows.isEmpty() && distance >= nearest() && distance <= farthest();
    }

    /** Reads between the lines: a distance halfway between two rows gets a speed halfway between theirs. */
    public Row at(double distance) {
        Row answer = new Row();
        answer.distance = distance;
        int i = Math.min(1, rows.size() - 1);
        while (i < rows.size() - 1 && rows.get(i).distance < distance) i++;
        Row a = rows.get(Math.max(0, i - 1)), b = rows.get(i);
        double part = b.distance > a.distance ? (distance - a.distance) / (b.distance - a.distance) : 0;
        part = Math.max(0, Math.min(1, part));             // never guess past either end of the table
        answer.rpm = mix(a.rpm, b.rpm, part);
        answer.rpmLow = mix(a.rpmLow, b.rpmLow, part);
        answer.rpmHigh = mix(a.rpmHigh, b.rpmHigh, part);
        answer.time = mix(a.time, b.time, part);
        answer.launchAngle = mix(a.launchAngle, b.launchAngle, part);
        return answer;
    }

    private static double mix(double a, double b, double part) {
        return a + (b - a) * part;
    }

    // ------------------------------------------------------------------ made by hand

    /** Each line is {distance in inches, wheel RPM, seconds in the air}, nearest first. At least two lines. */
    public static ShotTable byHand(double[][] lines) {
        ShotTable table = new ShotTable(false);
        for (double[] line : lines) {
            Row row = new Row();
            row.distance = line[0];
            row.rpm = line[1];
            row.rpmLow = line[1] * 0.97;
            row.rpmHigh = line[1] * 1.03;
            row.time = line[2];
            row.launchAngle = AimSettings.launchAngle;
            table.rows.add(row);
        }
        return table;
    }

    // ------------------------------------------------------------------ made by physics

    private static final double NEAREST = 8, FARTHEST = 90, GAP = 2;
    private static final double RPM_STEP = 60;

    public static ShotTable fromPhysics() {
        ShotTable table = new ShotTable(true);
        for (double d = NEAREST; d <= FARTHEST; d += GAP) {
            Row row = solve(d, 0, AimSettings.launchAngle);
            if (row != null) table.rows.add(row);
        }
        return table;
    }

    /**
     * The wheel speed for one spot, seen from the side. 0 is straight out from the opening, and our corner is about
     * 47 degrees. Null if nothing goes in from there. Use ShotTuner.spot() to get both numbers from a field position.
     */
    public static Row forSpot(double distance, double sideAngle) {
        return solve(distance, sideAngle, AimSettings.launchAngle);
    }

    /** Finds the wheel speed for one distance: try speeds from slow to fast, then zoom in. Null if none works. */
    static Row solve(double distance, double sideAngle, double launchAngle) {
        double aim = AimSettings.aimUp;
        double lastRpm = 0, lastUp = Double.NaN;
        for (double rpm = AimSettings.wheelMinRpm; rpm <= AimSettings.wheelMaxRpm; rpm += RPM_STEP) {
            double up = upFor(distance, sideAngle, rpm, launchAngle);
            if (lastUp < aim && up >= aim) {
                Row row = new Row();
                row.distance = distance;
                row.rpm = zoom(distance, sideAngle, launchAngle, lastRpm, rpm, aim);
                BallFlight ball = new BallFlight();
                shoot(ball, distance, sideAngle, row.rpm, launchAngle);
                if (!ball.wentIn()) return null;               // it gets there, but clips an edge on the way in
                row.time = ball.time;
                row.launchAngle = launchAngle + AimSettings.launchAnglePerRpm * row.rpm;
                row.rpmLow = edge(distance, sideAngle, launchAngle, row.rpm, -10);
                row.rpmHigh = edge(distance, sideAngle, launchAngle, row.rpm, 10);
                return row;
            }
            lastRpm = rpm;
            lastUp = up;
        }
        return null;
    }

    private static double zoom(double distance, double sideAngle, double launchAngle, double low, double high, double aim) {
        for (int i = 0; i < 14; i++) {
            double middle = (low + high) / 2;
            if (upFor(distance, sideAngle, middle, launchAngle) < aim) low = middle; else high = middle;
        }
        return (low + high) / 2;
    }

    /** Walks the speed up or down until the ball stops fitting. */
    private static double edge(double distance, double sideAngle, double launchAngle, double rpm, double step) {
        BallFlight ball = new BallFlight();
        double last = rpm;
        for (int i = 0; i < 150; i++) {
            if (!shoot(ball, distance, sideAngle, last + step, launchAngle) || !ball.wentIn()) break;
            last += step;
        }
        return last;
    }

    /** How far up the face a ball comes through, shot at the middle. Not-a-number if it never gets there. */
    private static double upFor(double distance, double sideAngle, double rpm, double launchAngle) {
        BallFlight ball = new BallFlight();
        return shoot(ball, distance, sideAngle, rpm, launchAngle) ? ball.up : Double.NaN;
    }

    private static final Hive ANY_HIVE = new Hive(Alliance.RED, HiveSide.REAR);

    private static boolean shoot(BallFlight ball, double distance, double sideAngle, double rpm, double launchAngle) {
        double speed = AimSettings.ballSpeedPerRpm * rpm + AimSettings.ballSpeedOffset;
        double angle = launchAngle + AimSettings.launchAnglePerRpm * rpm;
        double across = Math.sin(sideAngle), out = Math.cos(sideAngle), level = speed * Math.cos(angle);
        return ball.fly(ANY_HIVE.x + distance * across, ANY_HIVE.yAt(AimSettings.aimUp) + distance * out, AimSettings.exitHeight,
                -level * across, -level * out, speed * Math.sin(angle), ANY_HIVE);
    }

    /** The table as text, for the log, the Driver Station or a printout. */
    @Override
    public String toString() {
        StringBuilder s = new StringBuilder("distance  rpm   works from  to    seconds  angle\n");
        for (Row row : rows) {
            s.append(String.format(java.util.Locale.US, "%6.0f  %5.0f  %8.0f  %5.0f  %7.2f  %5.0f\n",
                    row.distance, row.rpm, row.rpmLow, row.rpmHigh, row.time, Math.toDegrees(row.launchAngle)));
        }
        return s.toString();
    }
}
