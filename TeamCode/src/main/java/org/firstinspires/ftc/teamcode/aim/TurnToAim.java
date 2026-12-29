package org.firstinspires.ftc.teamcode.aim;

/**
 * Aims by turning the whole robot, for when the turret stays facing front (or broke, or can't reach).
 *
 * The easy way is "turn faster the farther off you are". That works standing still. But when you drive past the HIVE
 * the target keeps swinging around, so the robot is always a few degrees behind and every ball misses.
 *
 * So this adds the swing itself: first turn as fast as the target is swinging, then a bit more to close the gap.
 * It's like tracking a car with a camera. You don't wait for it to leave the picture, you keep turning with it.
 */
public final class TurnToAim {
    private TurnToAim() {
    }

    /** Each radian off adds this many radians per second. Higher is quicker. Too high and the robot wiggles. */
    public static double PULL = 8;
    /** How hard it fights turning too fast or too slow. */
    public static double RESIST = 0.6;
    /** How quickly the robot can stop turning, radians per second, per second. Lower it if it swings past the target. */
    public static double BRAKING = 12;
    /** The fastest it may turn, radians per second. */
    public static double FASTEST = 4.5;

    /**
     * How fast to turn, in radians per second. Left is positive.
     *
     * @param off         how far the robot still has to turn (radians)
     * @param offRate     how fast that's changing right now (radians per second)
     * @param turningNow  how fast the robot is turning now (radians per second)
     */
    public static double turnSpeed(double off, double offRate, double turningNow) {
        double swing = offRate + turningNow;                 // how fast the target itself is swinging around
        // Close in: PULL times the gap. Far away: as fast as we can go and still stop in time.
        double close = Math.min(PULL * Math.abs(off), Math.sqrt(2 * BRAKING * Math.abs(off))) * Math.signum(off);
        double turn = swing + close;
        turn += RESIST * (turn - turningNow);
        return Math.max(-FASTEST, Math.min(FASTEST, turn));
    }
}
