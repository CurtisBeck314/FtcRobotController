package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.Settings;

/**
 * Counts shots by feeling the shooter wheel slow down. No sensor needed.
 *
 * Every ball takes about the same bite out of the wheel's speed (RPM_PER_BALL). WheelSpeed adds up
 * all the speed that went missing. Each time we're missing about half a bite more than we expected, that
 * was a ball, so we expect one more bite from then on.
 *
 * Last season's counter waited for the speed to come back up before it could count again. This one
 * doesn't have to, so four balls close together still count as four.
 *
 * NECTAR is heavier than POLLEN and takes a bigger bite. So a moment after each count we call that ball
 * finished, and whatever extra it took is part of the same ball.
 */
public final class ShotCounter {
    /** Two balls can't leave closer together than this. */
    private static final double SMALLEST_GAP = 0.09;
    /** This long after we count a ball, its whole bite has shown up in the speed. */
    private static final double ALL_THE_WAY_THROUGH = 0.05;

    private double sinceShot;
    private double expected;
    private double missing;
    private double forgiven;
    private boolean finished = true;        // the last ball is all the way through

    /**
     * Call once per loop. Returns true when a ball just went through.
     *
     * @param lost     all the speed the wheel has lost so far (see WheelSpeed)
     * @param canCount true only while balls could be going through
     */
    public boolean update(double lost, boolean canCount, double dt) {
        return update(lost, canCount, dt, Settings.Counting.RPM_PER_BALL);
    }

    /** The same, with a different RPM_PER_BALL. "3 Count Shots" uses this to try lots of them. */
    public boolean update(double lost, boolean canCount, double dt, double rpmPerBall) {
        sinceShot += dt;
        if (!canCount) {
            forgiven = lost - expected;
            expected = lost;
            missing = 0;
            return false;
        }
        // Slowly forgive small leftovers, so mistakes in our motor numbers don't add up into a ball.
        forgiven = (lost - expected) * Math.min(1, dt / Settings.Counting.FORGIVE_SECONDS);
        expected += forgiven;
        missing = expected - lost;
        if (!finished && sinceShot > ALL_THE_WAY_THROUGH) {
            finished = true;
            if (missing > 0) {
                expected = lost;
                missing = 0;
            }
        }
        if (missing > rpmPerBall * Settings.Counting.BITE_TO_COUNT && sinceShot > SMALLEST_GAP) {
            expected -= rpmPerBall;
            sinceShot = 0;
            finished = false;
            return true;
        }
        return false;
    }

    /** RPM the wheel lost since the last loop that wasn't a ball. It means our motor numbers are a bit off. */
    public double getForgiven() {
        return forgiven;
    }

    /** RPM missing right now. Crossing RPM_PER_BALL * BITE_TO_COUNT counts a ball. */
    public double getMissing() {
        return missing;
    }
}
