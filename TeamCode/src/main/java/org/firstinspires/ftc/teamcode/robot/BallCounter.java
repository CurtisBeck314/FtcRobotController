package org.firstinspires.ftc.teamcode.robot;

/**
 * Counts the balls going into the intake. No sensor needed.
 *
 * Every ball pushes back on the intake for a moment, so the motor has to push harder. That's a bump:
 *
 *     push        __          __
 *                /  \        /  \
 *     ----------/    \------/    \-----
 *               ball 1      ball 2
 *
 * A bump bigger than the line is a ball. Tiny ones are just the motor shaking. It doesn't wait for the push to come all
 * the way back down, so two balls close together still count as two.
 *
 * It works the same way as DipCounter in biobuzz_counter. The shooter has its own way, in ShotCounter.
 */
public final class BallCounter {
    private static final double SAME_BALL_SECONDS = 0.15;   // two bumps closer than this are one ball
    private static final double OVER_SECONDS = 0.5;         // it hasn't gone any higher for this long, so the bump is over

    private boolean started;
    private boolean inBump;
    private boolean counted;        // we already counted a ball for this bump
    private double low;             // the push before the bump
    private double high;            // the most it got to
    private double bump;
    private double sinceHigh;
    private double sinceBall = 9;
    private int count;

    /**
     * Call once per loop. Returns true on the loop where a ball is noticed.
     *
     * @param push how hard the intake is pushing, in amps
     * @param line a bump bigger than this is a ball
     * @param dt   seconds since the last call
     */
    public boolean update(double push, double line, double dt) {
        double tiny = line / 3;
        sinceBall += dt;
        sinceHigh += dt;
        if (!started) {
            started = true;
            inBump = false;
            startOver(push);
        }
        double before = high;
        if (push > high) {
            high = push;
            sinceHigh = 0;
        }

        if (!inBump) {
            // Remember the lowest push. If it stays a bit higher, slowly get used to that.
            if (push < low || push < high - tiny) high = push;
            low = Math.min(push, low + (push - low) * Math.min(1, dt));
            bump = push - low;
            if (bump < tiny) return false;
            inBump = true;
            counted = false;
        } else {
            bump += Math.max(0, push - before);
        }

        boolean newBall = !counted && bump > line && sinceBall > SAME_BALL_SECONDS;
        if (newBall) {
            counted = true;
            sinceBall = 0;
            count++;
        }
        // The bump is over when the push has started to come back down, or when it's done climbing.
        if (high - push > Math.max(tiny, bump / 5) || sinceHigh > OVER_SECONDS) {
            inBump = false;
            startOver(push);
        }
        return newBall;
    }

    private void startOver(double push) {
        low = push;
        high = push;
        sinceHigh = 0;
    }

    /** Forget the last bump (but keep the count). Call this when the motor stops. */
    public void restart() {
        started = false;
        inBump = false;
        bump = 0;
    }

    /** A ball is going through right now, and it isn't counted yet, because it was there before we started looking. */
    public void startWithBall(double push) {
        started = true;
        inBump = true;
        counted = true;
        startOver(push);
        sinceBall = 0;
        count++;
    }

    public int getCount() {
        return count;
    }

    /** How big the bump is that we're in, or the last one, in amps. */
    public double getBump() {
        return bump;
    }

    /** True while a ball is still pushing back. */
    public boolean isBallPassing() {
        return inBump && counted;
    }
}
