package org.firstinspires.ftc.teamcode.robot;

/**
 * Counts balls by watching a spinning wheel slow down. No sensor needed.
 *
 * When a ball goes through, the wheel slows, then recovers. We count one ball when the speed
 * falls DROP below its last high. Then we wait until it climbs RISE back up before we are ready
 * for the next ball. That way one ball can't count twice, and two balls close together still
 * count as two.
 *
 * The intake uses this. The shooter has a better way, in ShotCounter.
 */
public final class BallCounter {
    private boolean ready = true;
    private double high;
    private double low;
    private boolean started;
    private int count;

    /**
     * Call once per loop with the wheel's speed. Returns true on the loop where a ball is noticed.
     *
     * @param drop how far the speed has to fall to count a ball
     * @param rise how far it has to climb back before the next ball can count
     */
    public boolean update(double speed, double drop, double rise) {
        if (!started) {
            started = true;
            high = speed;
        }
        if (ready) {
            high = Math.max(high, speed);
            if (high - speed > drop) {
                ready = false;
                low = speed;
                count++;
                return true;
            }
        } else {
            low = Math.min(low, speed);
            if (speed - low > rise) {
                ready = true;
                high = speed;
            }
        }
        return false;
    }

    /** Forget the last high and low (but keep the count). Call this when the motor stops or changes speed. */
    public void restart() {
        ready = true;
        started = false;
    }

    /** A ball is going through right now, and it's already counted. Wait for the speed to come back up. */
    public void startWithBall() {
        started = true;
        ready = false;
        low = Double.MAX_VALUE;
    }

    public int getCount() {
        return count;
    }

    /** True while the wheel is still slowed down by a ball. */
    public boolean isBallPassing() {
        return !ready;
    }
}
