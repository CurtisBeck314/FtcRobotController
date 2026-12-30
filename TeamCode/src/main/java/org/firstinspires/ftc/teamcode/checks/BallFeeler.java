package org.firstinspires.ftc.teamcode.checks;

import java.util.Arrays;

/**
 * Feels a ball going out, for "One Ball". Every ball takes speed from the shooter wheel. Flywheel.getLostRpm() is all the speed
 * the wheel lost so far that the battery can't explain. So we look at how much it lost just now:
 *
 *   missing = the usual lost speed a moment ago (the middle one of the last loops), minus the lost speed now
 *
 * (The lost speed also climbs slowly by itself, so that gets taken out first.)
 *
 * On the real robot at 3000 RPM (Dec 29): without a ball it was never more than 104. One ball was 180 to 400, and with only the
 * transfer pushing it was 260. Three or four together were 501 to 629. We only measured balls at 3000 RPM. A ball takes a smaller
 * bite out of a slower wheel, so then the lines are lower too. But never under LOWEST_LINE, because the wheel wanders by itself
 * (up to 57 between 2000 and 2900 RPM).
 */
final class BallFeeler {
    private static final double AT_RPM = 3000;
    private static final double ONE_BALL = 130;
    private static final double LOWEST_LINE = 90;
    private static final double TWO_BALLS = 450;
    /** The same when only the transfer pushed. In One Ball's first round one ball was 250 to 274 that way. */
    private static final double TWO_BALLS_SLOW = 360;
    /** After the first touch, keep adding up this long. A second ball that comes in that time is in the same number. */
    private static final double LOOK_SECONDS = 0.35;

    private double part = 1;        // how big a bite is, compared to the one at 3000 RPM

    private final double[] times = new double[128];
    private final double[] losts = new double[128];
    private int saved;
    private double usual;
    private double usualAt;
    private double climb;           // the lost speed also climbs slowly all by itself, because our motor numbers are never perfect
    private boolean knowsClimb;
    private double missing;
    private double most;
    private double feltAt = Double.NaN;
    private boolean afterBall;      // the last ball was a moment ago, so there's nothing new yet to compare with

    /** How fast the wheel is going to be. */
    void setRpm(double rpm) {
        part = rpm / AT_RPM;
    }

    /** More than this was two balls. A slower wheel loses less to a ball, but it wobbles just as much. So the line comes down less than the ball does. */
    double getTwoBalls(boolean withIntake) {
        return (withIntake ? TWO_BALLS : TWO_BALLS_SLOW) * part + 100 * (1 - part);
    }

    /**
     * Call once per loop. True on the one loop where it feels a ball.
     *
     * @param lost     Flywheel.getLostRpm()
     * @param tooSlow  how far the hub says the wheel is under its target. Without a ball that was never more than 43 on the real robot,
     *                 and every ball made it 86 or more. So together with some lost speed that's a ball too
     * @param watching false while the wheel is off or still speeding up
     */
    boolean update(double time, double lost, double tooSlow, boolean watching) {
        if (!watching) {
            saved = 0;
            missing = 0;
            feltAt = Double.NaN;
            afterBall = false;
            return false;
        }
        if (isFeeling()) {
            missing = usual + climb * (time - usualAt) - lost;
            boolean more = missing > most + 10;
            most = Math.max(most, missing);
            // It's still losing speed? Then another ball is touching it right now, so wait for all of it.
            if (time - feltAt < LOOK_SECONDS || (more && time - feltAt < LOOK_SECONDS + 0.15)) return false;
            feltAt = Double.NaN;
            saved = 0;          // what's usual is different now
            usual = lost;       // until there's enough of the new one
            usualAt = time;
            afterBall = true;
        }
        times[saved % times.length] = time;
        losts[saved % times.length] = lost;
        saved++;
        missing = 0;
        double recent = middle(time, 0.15, 0.45);
        if (Double.isNaN(recent)) {
            if (!afterBall) return false;
            missing = usual + climb * (time - usualAt) - lost;
            if (missing < Math.max(LOWEST_LINE, ONE_BALL * part)) return false;
            feltAt = time;
            most = missing;
            return true;
        }
        afterBall = false;
        double older = middle(time, 0.65, 0.95);
        if (!Double.isNaN(older)) {
            double now = (recent - older) / 0.5;
            climb = knowsClimb ? climb + (now - climb) * 0.05 : now;
            knowsClimb = true;
        }
        usual = recent;
        usualAt = time - 0.3;
        missing = usual + climb * 0.3 - lost;
        boolean gotSlow = tooSlow > Math.max(LOWEST_LINE, 110 * part) && missing > 40;
        if (missing < Math.max(LOWEST_LINE, ONE_BALL * part) && !gotSlow) return false;
        feltAt = time;
        most = missing;
        return true;
    }

    /** The middle one of all the numbers from this long ago. */
    private double middle(double now, double from, double to) {
        double[] some = new double[Math.min(saved, times.length)];
        int count = 0;
        for (int i = 0; i < some.length; i++) {
            double ago = now - times[i];
            if (ago > from && ago < to) some[count++] = losts[i];
        }
        if (count < 3) return Double.NaN;
        Arrays.sort(some, 0, count);
        return some[count / 2];
    }

    /** A ball just went out, and it's still adding up. */
    boolean isFeeling() {
        return !Double.isNaN(feltAt);
    }

    /** All the speed the last ball (or balls) took. */
    double getMost() {
        return most;
    }

    double getMissing() {
        return missing;
    }
}
