package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.Settings;

/**
 * Counts shots by feeling the shooter wheel slow down. No sensor needed.
 *
 * WheelSpeed adds up all the speed that went missing. When enough goes missing at once, that was a ball.
 *
 * Four balls leave in about a quarter second, so we can't wait for the wheel to get its speed back. Instead:
 *   - What goes missing right after a ball still belongs to that ball. (NECTAR is heavier and takes more. That doesn't matter then.)
 *   - Right behind a ball, the next one needs less to count, because it's hidden in the first one's dip.
 * Played back on a real log (Dec 29, 3000 RPM), this counts 4, 3 and 3 balls in a clump right, and nothing without a ball.
 */
public final class ShotCounter {
    /** Two balls can't leave closer together than this. On the real robot they were about 0.07 seconds apart. */
    private static final double SAME_BALL = 0.05;
    /** For this long after a ball, the next one may be right behind it. */
    private static final double RIGHT_BEHIND = 0.15;
    private static final double LESS_FOR_THE_NEXT = 0.6;

    private double sinceShot = 9;
    private double expected;
    private double missing;
    private double forgiven;

    /**
     * Call once per loop. Returns true when a ball just went through.
     *
     * @param lost       all the speed the wheel has lost so far (see WheelSpeed)
     * @param canCount   true only while balls could be going through
     * @param rpmPerBall the bite one ball takes at this speed. "3 Count Shots" uses this to try lots of them
     */
    public boolean update(double lost, boolean canCount, double dt, double rpmPerBall) {
        sinceShot += dt;
        if (!canCount) {
            forgiven = lost - expected;
            expected = lost;
            missing = 0;
            return false;
        }
        // The hub's speed is an average, so one ball's dip can show up in two readings. When a loop is slow, the next loop still belongs to it.
        if (sinceShot < Math.max(SAME_BALL, 1.5 * dt)) {
            forgiven = 0;
            expected = lost;
            missing = 0;
            return false;
        }
        // Slowly forgive small leftovers, so mistakes in our motor numbers don't add up into a ball.
        forgiven = (lost - expected) * Math.min(1, dt / Settings.Counting.FORGIVE_SECONDS);
        expected += forgiven;
        missing = expected - lost;
        double line = Math.max(Settings.Counting.SMALLEST_DIP, rpmPerBall * Settings.Counting.BITE_TO_COUNT);
        if (missing < line * (sinceShot < RIGHT_BEHIND ? LESS_FOR_THE_NEXT : 1)) return false;
        sinceShot = 0;
        return true;
    }

    /** RPM the wheel lost since the last loop that wasn't a ball. It means our motor numbers are a bit off. */
    public double getForgiven() {
        return forgiven;
    }

    /** RPM missing right now. Crossing RPM_PER_BALL * BITE_TO_COUNT counts a ball, but never less than SMALLEST_DIP. */
    public double getMissing() {
        return missing;
    }
}
