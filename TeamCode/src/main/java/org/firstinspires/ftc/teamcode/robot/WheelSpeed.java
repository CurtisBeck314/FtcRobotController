package org.firstinspires.ftc.teamcode.robot;

/**
 * Works out how fast the shooter wheel is really going right now, and how much speed it lost for no
 * reason we know of (which means a ball).
 *
 * Why we need it: the hub's speed reading is really "how many ticks in the last 0.05 seconds". So
 * it's always a little late, and on a 28-tick motor it can only move in jumps of about 43 RPM.
 * That's too rough to hold a speed within 1%, and a ball only costs about 100 RPM.
 *
 * So we keep a pretend wheel next to the real one. Every loop:
 *   1. Guess. We know the voltage, and we know the motor's numbers, so we know how much the pretend
 *      wheel should speed up or slow down.
 *   2. Compare. What would the hub have said about the pretend wheel? (Its average over the same
 *      last 0.05 seconds.) How far off is that from what the hub said about the real one?
 *   3. Correct the pretend wheel by a part of that difference.
 * The pretend wheel is smooth and not late. Engineers call this an observer, and a Kalman filter
 * is a fancier version of the same idea.
 *
 * The corrections are useful too. If we keep having to slow the pretend wheel down, then something
 * is slowing the real one that isn't the voltage or friction. That's a ball going through.
 */
public final class WheelSpeed {
    /** The hub measures speed over this many seconds. It's built into the REV hub. */
    private static final double HUB_WINDOW = 0.050;
    private static final int MEMORY = 64;

    private boolean started;
    private double time;
    private double rpm;             // how fast the pretend wheel is going
    private double turns;           // how many turns it has made
    private double lostRpm;         // all the corrections added up. Goes down when balls go through.

    // The last 64 loops of the pretend wheel, so we can look back 0.05 seconds.
    private final double[] pastTime = new double[MEMORY];
    private final double[] pastTurns = new double[MEMORY];
    private int next;
    private int saved;

    /**
     * Call once per loop.
     *
     * @param hubRpm what the hub says
     * @param volts  what we've been giving the motor since the last call
     * @param dt     seconds since the last call
     * @param coast  RPM the wheel loses every second when nothing pushes it. 0 if we never measured it
     * @param smooth seconds. Bigger is smoother but slower to notice changes
     */
    public double update(double hubRpm, double volts, double dt,
                         double kS, double kV, double kA, double coast, double smooth) {
        // A silly number typed on the live page can blow this math up. Then start over, or it never comes back.
        boolean blewUp = !(Math.abs(rpm) < 1e5 && Math.abs(lostRpm) < 1e9);
        if (blewUp) lostRpm = 0;
        if (!started || dt > 0.2 || blewUp) {
            started = true;
            rpm = hubRpm;
            saved = 0;
            return rpm;
        }
        if (dt <= 0) return rpm;

        // 1. Guess
        double before = rpm;
        rpm += speedUp(rpm, volts, kS, kV, kA, coast) * dt;
        turns += (before + rpm) / 2 / 60 * dt;
        time += dt;
        pastTime[next] = time;
        pastTurns[next] = turns;
        next = (next + 1) % MEMORY;
        if (saved < MEMORY) saved++;

        // 2. Compare
        double turnsBack = turnsAt(time - HUB_WINDOW);
        if (Double.isNaN(turnsBack)) return rpm;        // not enough history yet
        double hubWouldSay = (turns - turnsBack) / HUB_WINDOW * 60;
        double off = hubRpm - hubWouldSay;

        // 3. Correct. The past was off by the same amount, so fix that too.
        double fix = off * Math.min(1, dt / smooth);
        rpm += fix;
        lostRpm += fix;
        for (int i = 0; i < saved; i++) pastTurns[i] += fix * (pastTime[i] - time) / 60;
        return rpm;
    }

    /** How fast a wheel speeds up (RPM per second) at this voltage with nothing touching it. */
    static double speedUp(double rpm, double volts, double kS, double kV, double kA, double coast) {
        double push = volts - kV * rpm;
        if (rpm < 5) return (push - Math.max(-kS, Math.min(kS, push))) / kA;    // standing still: friction holds it until we push harder
        // A REV hub sends power in quick pulses and lets go of the motor in between. So it can push the wheel, but it
        // can't hold it back. However little we give it, the wheel never slows down faster than it does by itself.
        double byItself = coast > 0 ? coast : kS / kA;
        return Math.max((push - kS) / kA, -byItself);
    }

    /** How many turns the pretend wheel had made at some moment in the past. */
    private double turnsAt(double when) {
        for (int back = 1; back < saved; back++) {
            int older = (next - 1 - back + 2 * MEMORY) % MEMORY;
            if (pastTime[older] <= when) {
                int newer = (older + 1) % MEMORY;
                double part = (when - pastTime[older]) / (pastTime[newer] - pastTime[older]);
                return pastTurns[older] + part * (pastTurns[newer] - pastTurns[older]);
            }
        }
        return Double.NaN;
    }

    /** Speed the wheel lost that the voltage can't explain, added up since the start. */
    public double getLostRpm() {
        return lostRpm;
    }
}
