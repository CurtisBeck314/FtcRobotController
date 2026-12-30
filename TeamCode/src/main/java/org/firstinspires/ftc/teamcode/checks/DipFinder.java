package org.firstinspires.ftc.teamcode.checks;

/**
 * Finds the dips in the shooter wheel's speed. Every ball slows the wheel down for a moment, and that's how "Feed Study"
 * knows that one went out.
 *
 * It's like ShotCounter, but it doesn't need to know how big a dip is. It measures that. One dip lasts until the wheel stops
 * losing speed, so a slow ball that rubs for a long time is still one dip.
 */
final class DipFinder {
    /** The wheel lost nothing more for this long, so the ball is through. */
    private static final double THROUGH_SECONDS = 0.04;
    private static final double LONGEST_SECONDS = 0.25;
    /** A dip is only a ball if this much speed is missing, in RPM. The real wheel wobbles by up to 47 without a ball. */
    static final double SMALLEST_LINE = 75;

    private double line = SMALLEST_LINE;
    private double expected;        // what the lost speed would be without balls
    private double lowest;
    private double sinceDrop;
    private double startedAt = Double.NaN;      // NaN while there's no dip
    private double lastSize;
    private double lastSeconds;
    private boolean justEnded;

    /**
     * Call once per loop. Returns true on the loop where a new dip starts.
     *
     * @param lost     all the speed the wheel has lost so far (Flywheel.getLostRpm())
     * @param watching false while no ball can go out. Then nothing is a dip
     * @param settled  false right after a motor started. The battery sags then, and that looks a bit like a ball
     */
    boolean update(double time, double dt, double lost, boolean watching, boolean settled) {
        justEnded = false;
        if (!watching) {
            if (inDip()) end(time, lost);
            expected = lost;
            return false;
        }
        if (inDip()) {
            if (lost < lowest - 4) {
                lowest = lost;
                sinceDrop = 0;
            } else sinceDrop += dt;
            if (sinceDrop > THROUGH_SECONDS || time - startedAt > LONGEST_SECONDS) end(time, lost);
            return false;
        }
        // Right after a ball the wheel gets some of its speed back fast. Follow that quickly, or the next ball looks too small.
        expected += (lost - expected) * Math.min(1, dt / (lost > expected ? 0.05 : 0.3));
        if (!settled || expected - lost < line) return false;
        startedAt = time;
        lowest = lost;
        sinceDrop = 0;
        return true;
    }

    private void end(double time, double lost) {
        lastSize = expected - lowest;
        lastSeconds = time - startedAt;
        startedAt = Double.NaN;
        expected = lost;
        justEnded = true;
    }

    boolean inDip() {
        return !Double.isNaN(startedAt);
    }

    /** True on the one loop where a dip is over. Then getSize() and getSeconds() are about that one. */
    boolean justEnded() {
        return justEnded;
    }

    /** How much speed that ball took, in RPM. */
    double getSize() {
        return lastSize;
    }

    double getSeconds() {
        return lastSeconds;
    }

    void setLine(double rpm) {
        line = Math.max(SMALLEST_LINE, rpm);
    }

    double getLine() {
        return line;
    }
}
