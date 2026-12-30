package org.firstinspires.ftc.teamcode.aim;

/**
 * How hard to run the turret servo so the turret gets to an angle and stays there. All angles are degrees, left is plus.
 *
 * A spinning servo turns power into speed: twice the power, twice the speed. So this first picks a speed, then turns it into power:
 *   1. Keep up. If the target itself is moving, turn at that speed.
 *   2. Catch up. The farther off it is, the faster it turns. But never so fast that it can't stop in time.
 *   3. Remember what's still coming. Our servo does what we say a tenth of a second late (measured Dec 29), and in that time the
 *      turret can turn 27 degrees. So this keeps a list of the last orders, adds up how far they will still turn it, and starts from
 *      there. It's like a slow shower: you don't turn the knob again until the water you already asked for has come out.
 *      Without this our turret would swing back and forth around the target and never stop.
 *
 * It never runs toward an end of its travel faster than it can stop before it. And if the turret doesn't go where we push it,
 * isStuck() turns true and the power stays 0. Then it's jammed, turns the wrong way, or its position wire came loose.
 */
public final class TurretPower {
    // "Turret Tune" measures these four.
    /** GUESS. Degrees per second for full power, if it kept getting faster the way it does at small powers. The real one stops getting faster
     *  long before that (MOST_POWER), so this number is bigger than its real top speed of 267. */
    public static double SPEED_AT_FULL_POWER = 560;
    /** GUESS. Less power than this doesn't move it. */
    public static double LEAST_POWER = 0.05;
    /** Seconds from giving an order until the turret does it. The first real pushes say 0.10. A bit too high is better than too low. */
    public static double LATE = 0.12;
    /** More power than this doesn't make it faster. 0.50 was already full speed, maybe even less is. */
    public static double MOST_POWER = 0.50;

    /** Each degree off adds this many degrees per second. Higher is quicker. If it wiggles around the target, make it smaller. */
    public static double PULL = 12;
    /** How quickly it can stop, degrees per second, every second. If it swings past the target after a big turn, make it smaller. */
    public static double BRAKING = 2500;
    /** Closer than this many degrees it lets the servo hold still, so it doesn't buzz. */
    public static double CLOSE = 1.0;
    /** How quickly it adds power when it's stuck just short of the target. */
    public static double NUDGE = 0.2;
    /** If it should have turned this many degrees by now, but it hasn't even turned 2, it's stuck. */
    public static double STUCK = 30;

    // The last orders: the speed each one gives, and for how long it was given. The newest is number `count - 1`.
    private final double[] speeds = new double[100], seconds = new double[100];
    private int count;

    private double nudge;           // a bit of extra power that grows while the turret is stuck just short of the target
    private double pushedFrom, shouldHave;              // where it was when it last got somewhere, and how far it should have turned since. Left is +
    private boolean stuck;
    private boolean resting;        // it doesn't get any closer, but it's close enough

    /**
     * Call this every loop. Returns the power for the servo, -1 to 1, where plus turns the turret left.
     *
     * @param target     where it should point
     * @param targetRate how fast that's changing, degrees per second. 0 if it isn't
     * @param angle      where it points now (TurretAngle.getAngle)
     * @param rate       how fast it's turning now (TurretAngle.getRate)
     * @param min        the farthest right it may go
     * @param max        the farthest left it may go
     * @param dt         seconds since the last call
     */
    public double get(double target, double targetRate, double angle, double rate, double min, double max, double dt) {
        if (count > 0) {
            seconds[(count - 1) % 100] = dt;                            // the last order counted until now
            // Only what the servo really got. Pushes left and right cancel out, and it slowly forgets the old ones.
            shouldHave += speeds[(count - 1) % 100] * Math.min(dt, 0.1);
            shouldHave -= clamp(shouldHave, 4 * dt);
        }
        double power = stuck ? 0 : pick(target, targetRate, angle, rate, min, max, dt);
        boolean near = Math.abs(Math.max(min, Math.min(max, target)) - angle) < 4;
        double got = (angle - pushedFrom) * Math.signum(shouldHave);
        if (count == 0 || got > 2 || resting && !near) shouldHave = 0;  // it got somewhere, or it starts over
        if (shouldHave == 0 || got < 0) pushedFrom = angle;             // or it's still rolling the other way
        if (!near) resting = false;
        // Close to an end it gets less room, because a wire that sticks could hide that it still turns.
        double room = Math.max(0, shouldHave > 0 ? max - angle : angle - min);
        // What we ordered in the last moment can't have happened yet, so leave that out.
        if (Math.abs(shouldHave) - Math.abs(stillComing()) > Math.min(STUCK, 10 + 0.6 * room)) {
            if (near) resting = true;
            else stuck = true;
        }
        if (stuck || resting) power = 0;
        speeds[count++ % 100] = speedAt(power);
        return power;
    }

    /** Call this right after get() if the servo got less than get() said. Then we don't wait for a turn that isn't coming. */
    public void reallySent(double power) {
        if (count > 0) speeds[(count - 1) % 100] = speedAt(power);
    }

    private static double speedAt(double power) {
        return Math.signum(power) * Math.max(0, Math.abs(power) - LEAST_POWER) / (1 - LEAST_POWER) * SPEED_AT_FULL_POWER;
    }

    /** How many degrees it will still turn because of orders we already gave: the ones from the last LATE seconds. */
    private double stillComing() {
        double degrees = 0, left = LATE;
        for (int i = count - 1; i >= 0 && i > count - 100 && left > 0; i--) {
            degrees += speeds[i % 100] * Math.min(left, seconds[i % 100]);
            left -= seconds[i % 100];
        }
        return degrees;
    }

    private double pick(double target, double targetRate, double angle, double rate, double min, double max, double dt) {
        target = Math.max(min, Math.min(max, target));
        double soon = angle + stillComing();                            // where it will be when it hears this order
        double off = target + targetRate * LATE - soon;
        double speed = targetRate + catchUp(off);
        // Stop in time for both ends.
        speed = Math.min(speed, catchUp(max - soon));
        speed = Math.max(speed, catchUp(min - soon));

        double left = target - angle;
        if (Math.abs(left) < CLOSE && Math.abs(targetRate) < 5) {
            nudge = 0;
            if (Math.abs(rate) < 40) return 0;                          // the servos hold it by themselves
        }
        if (nudge * left < 0) nudge = 0;                                // it's on the other side now
        if (Math.abs(rate) < 8) nudge = clamp(nudge + NUDGE * left * Math.min(dt, 0.05), 0.10);     // it sits still but isn't there yet, so push a little more

        double least = LEAST_POWER * clamp(speed / 5, 1);
        return clamp(speed / SPEED_AT_FULL_POWER * (1 - LEAST_POWER) + least + nudge, MOST_POWER);
    }

    /** How fast to go with this many degrees left. */
    private static double catchUp(double off) {
        double most = Math.min(PULL * Math.abs(off), Math.sqrt(2 * BRAKING * Math.abs(off)));
        return Math.signum(off) * Math.min(most, SPEED_AT_FULL_POWER);
    }

    private static double clamp(double v, double most) { return Math.max(-most, Math.min(most, v)); }

    /** True: we pushed, but it didn't turn that way. The power stays 0 until reset(). */
    public boolean isStuck() { return stuck; }

    /** Call this when the turret has been off for a while, or to try again after it got stuck. */
    public void reset() { nudge = shouldHave = count = 0; stuck = resting = false; }
}
