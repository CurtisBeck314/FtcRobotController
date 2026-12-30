package org.firstinspires.ftc.teamcode.aim;

/**
 * How hard to run the two turret servos so the turret gets to an angle and stays there. All angles are degrees, left is plus.
 *
 * A spinning servo turns power into speed: twice the power, twice the speed. So this first picks a speed, then turns it into power:
 *   1. Keep up. If the target itself is moving, turn at that speed.
 *   2. Catch up. The farther off it is, the faster it turns. But never so fast that it can't stop in time.
 *   3. The servos do what we say a moment late. So go by where the turret will be then, not where it is now.
 *
 * It never runs toward an end of its travel faster than it can stop before it. And if the turret doesn't go where we push it,
 * isStuck() turns true and the power stays 0. Then it's jammed, turns the wrong way, or its position wire came loose.
 */
public final class TurretPower {
    /** GUESS. Degrees per second at full power. "Turret Servo Check" measures these three. */
    public static double SPEED_AT_FULL_POWER = 230;
    /** GUESS. Less power than this doesn't move it. */
    public static double LEAST_POWER = 0.05;
    /** GUESS. Seconds from giving an order until the turret does it. A bit too low is better than too high. */
    public static double LATE = 0.06;

    /** Each degree off adds this many degrees per second. Higher is quicker. If it wiggles around the target, make it smaller. */
    public static double PULL = 10;
    /** How quickly it can stop, degrees per second, every second. If it swings past the target, make it smaller. */
    public static double BRAKING = 1500;
    /** Closer than this many degrees it lets the servos hold still, so they don't buzz. */
    public static double CLOSE = 0.6;
    /** How quickly it adds power when it's stuck just short of the target. */
    public static double NUDGE = 0.2;
    /** The most power we ever use. */
    public static double MOST_POWER = 1.0;
    /** If it should have turned this many degrees by now, but it hasn't even turned 2, it's stuck. */
    public static double STUCK = 45;

    private double nudge;           // a bit of extra power that grows while the turret is stuck just short of the target
    private double pushedFrom, shouldHave, direction;   // the farthest back it was in this push, how far it should have turned since, and which way
    private boolean stuck;

    /**
     * Call this every loop. Returns the power for both servos, -1 to 1, where plus turns the turret left.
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
        double power = stuck ? 0 : pick(target, targetRate, angle, rate, min, max, dt);
        if (power * direction <= 0 || (angle - pushedFrom) * direction > 2) {
            pushedFrom = angle;                                         // a new push, or it got somewhere
            shouldHave = 0;
            direction = Math.signum(power);
        }
        if ((angle - pushedFrom) * direction < 0) pushedFrom = angle;   // it's still rolling the other way
        shouldHave += Math.max(0, Math.abs(power) - LEAST_POWER) * SPEED_AT_FULL_POWER * Math.min(dt, 0.05);
        if (shouldHave > STUCK) stuck = true;
        return stuck ? 0 : power;
    }

    private double pick(double target, double targetRate, double angle, double rate, double min, double max, double dt) {
        target = Math.max(min, Math.min(max, target));
        double soon = angle + rate * LATE;                              // where it will be when it hears this order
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
    public void reset() { nudge = shouldHave = direction = 0; stuck = false; }
}
