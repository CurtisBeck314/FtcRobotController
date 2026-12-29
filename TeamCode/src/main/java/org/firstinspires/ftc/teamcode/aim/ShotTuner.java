package org.firstinspires.ftc.teamcode.aim;

import org.firstinspires.ftc.teamcode.shared.Alliance;
import org.firstinspires.ftc.teamcode.shared.HiveSide;

/**
 * Tunes the shooter in about ten balls. After each shot a person says what it did: in, short or long.
 *
 *     double rpm = tuner.nextRpm(distance);              // the wheel speed that will teach us the most
 *     ...shoot one ball at that speed and watch it...
 *     tuner.add(distance, wheelRpm, ShotTuner.Saw.SHORT);
 *     ...after about ten...
 *     tuner.use();                                       // puts the answers into AimSettings
 *
 * How it thinks: it keeps a list of every robot we MIGHT have (each ball speed per RPM, each launch angle) and a
 * score for each. It flies a pretend ball for every one. If you say "short", the robots that would have shot short
 * gain points and the others lose. After a few shots only the ones that act like our robot are left.
 * It's the game of twenty questions. That's also why it asks for speeds near the edges, and why some shots
 * miss on purpose: a shot everyone knows will go in teaches nothing.
 *
 * Shoot from two different distances, because one distance can't tell "fast and steep" from "slow and flat".
 * On the field that's our back on the wall straight out from the opening, then the corner. The corner looks at the
 * opening from the side, so give it the side angle too:
 *     double[] spot = ShotTuner.spot(turretX, turretY, hive);      // {inches, side angle}
 *     tuner.add(spot[0], spot[1], wheelRpm, saw);
 * On a practice stand, with nothing in the way, 42 and 60 inches straight out work well and the side angle is 0.
 */
public class ShotTuner {
    public enum Saw { IN, SHORT, LONG }

    private static final int SPEEDS = 81, ANGLES = 11, FLIGHTS = 66;
    private static final double SLOWEST = 100, SPEED_STEP = 4;             // ball speeds to fly, inches per second

    /** The robots we might have. */
    private final double[] perRpm = new double[SPEEDS], angle = new double[ANGLES];
    private final double[][] score = new double[SPEEDS][ANGLES];
    private int shots = 0;

    /** For each launch angle and ball speed, from one distance: how far up the opening it lands... */
    private final double[][] landsAt = new double[ANGLES][FLIGHTS];
    /** ...the chance it goes in, short or long (in that order), and how unsure that leaves us. */
    private final double[][][] odds = new double[3][ANGLES][FLIGHTS];
    private final double[][] unsure = new double[ANGLES][FLIGHTS];
    private double flownDistance = -1, flownSide;

    /** Starts from the numbers in AimSettings now. They only need to be roughly right (within about a third). */
    public ShotTuner() {
        for (int i = 0; i < SPEEDS; i++) {
            double part = (i - SPEEDS / 2) / (double) (SPEEDS / 2);                 // -1 to 1
            perRpm[i] = AimSettings.ballSpeedPerRpm * Math.exp(0.32 * part);
            for (int j = 0; j < ANGLES; j++) {
                angle[j] = AimSettings.launchAngle + Math.toRadians(j - ANGLES / 2) * 1.75;
                double offAngle = (j - ANGLES / 2) * 1.75 / 3.0;                     // we trust the angle to about 3 degrees
                score[i][j] = -0.5 * sq(0.32 * part / 0.18) - 0.5 * sq(offAngle);   // and the speed to about 18 percent
            }
        }
    }

    /**
     * {distance, side angle} for a turret at this spot on the field. The side angle is 0 straight out from the opening,
     * and 90 degrees would be level with it. Left or right doesn't matter, because the opening is the same both ways.
     */
    public static double[] spot(double turretX, double turretY, Hive hive) {
        double across = turretX - hive.x, out = hive.side * (turretY - hive.yAt(AimSettings.aimUp));
        return new double[]{Math.hypot(across, out) - AimSettings.exitForward, Math.abs(Math.atan2(across, out))};
    }

    /** Tell it about one shot taken straight on. Distance is level inches from where the ball leaves to the opening. */
    public void add(double distance, double wheelRpm, Saw saw) { add(distance, 0, wheelRpm, saw); }

    /** Tell it about one shot taken from the side. */
    public void add(double distance, double sideAngle, double wheelRpm, Saw saw) {
        if (!(distance > 10 && distance < 150) || !(wheelRpm > 300) || !(Math.abs(sideAngle) < 1.4)) return;
        flyAll(distance, sideAngle);
        double best = -1e18;
        for (int i = 0; i < SPEEDS; i++) {
            for (int j = 0; j < ANGLES; j++) {
                double p = between(odds[saw.ordinal()][j], perRpm[i] * wheelRpm);
                score[i][j] += Math.log(0.03 + 0.94 * p);              // people make mistakes and balls do odd things
                best = Math.max(best, score[i][j]);
            }
        }
        for (double[] row : score) for (int j = 0; j < ANGLES; j++) row[j] -= best;
        shots++;
    }

    public int shots() { return shots; }

    /** The wheel speed that would teach us the most from here. */
    public double nextRpm(double distance) { return nextRpm(distance, 0); }
    public double nextRpm(double distance, double sideAngle) { return pick(distance, sideAngle, true); }

    /** The wheel speed most likely to go in from here, from what we know so far. */
    public double bestRpm(double distance) { return bestRpm(distance, 0); }
    public double bestRpm(double distance, double sideAngle) { return pick(distance, sideAngle, false); }

    /** How likely that best shot is to go in, 0 to 1. Above about 0.9 the tuning is good enough to stop. */
    public double sureness(double distance) { return sureness(distance, 0); }
    public double sureness(double distance, double sideAngle) {
        return overall(bestRpm(distance, sideAngle))[Saw.IN.ordinal()];
    }

    /** The answers: {ball speed per RPM, launch angle}. */
    public double[] answer() {
        double total = 0, speed = 0, tilt = 0;
        for (int i = 0; i < SPEEDS; i++) for (int j = 0; j < ANGLES; j++) {
            double w = Math.exp(score[i][j]);
            total += w;
            speed += w * perRpm[i];
            tilt += w * angle[j];
        }
        return new double[]{speed / total, tilt / total};
    }

    /** Puts the answers into AimSettings. Call aimer.rebuild() after. The program that uses this keeps them on the robot. */
    public void use() {
        double[] a = answer();
        AimSettings.ballSpeedPerRpm = a[0];
        AimSettings.ballSpeedOffset = 0;
        AimSettings.launchAngle = a[1];
        AimSettings.launchAnglePerRpm = 0;
    }

    // ------------------------------------------------------------------ the thinking

    private double pick(double distance, double sideAngle, boolean toLearn) {
        flyAll(distance, sideAngle);
        double[] a = answer();
        double best = 0, bestWorth = -1;
        // The speed that lands in the middle, if our answer so far is right. Look 20 percent either side of it.
        double middle = speedFor(a[1]) / a[0];
        for (double rpm = middle * 0.80; rpm <= middle * 1.20; rpm += middle * 0.01) {
            if (rpm < AimSettings.wheelMinRpm || rpm > AimSettings.wheelMaxRpm) continue;
            double[] o = overall(rpm);
            // How much do the possible robots disagree about this shot? If they all agree, it teaches nothing.
            double teaches = -o[3];
            for (int k = 0; k < 3; k++) teaches -= o[k] * Math.log(o[k]);
            double worth = toLearn ? teaches : o[Saw.IN.ordinal()];
            if (worth > bestWorth) {
                bestWorth = worth;
                best = rpm;
            }
        }
        return best;
    }

    /** All the possible robots together: the chance of in, short and long at this RPM, and how unsure each one is. */
    private double[] overall(double rpm) {
        double total = 0;
        double[] sum = new double[4];
        for (int i = 0; i < SPEEDS; i++) for (int j = 0; j < ANGLES; j++) {
            if (score[i][j] < -10) continue;                                // ruled out
            double w = Math.exp(score[i][j]), speed = perRpm[i] * rpm;
            total += w;
            for (int k = 0; k < 3; k++) sum[k] += w * between(odds[k][j], speed);
            sum[3] += w * between(unsure[j], speed);
        }
        for (int k = 0; k < 4; k++) sum[k] /= total;
        return sum;
    }

    /** Reads a row of the flight table at any ball speed, in between the ones we flew. */
    private static double between(double[] row, double speed) {
        double slot = Math.max(0, Math.min(FLIGHTS - 1.001, (speed - SLOWEST) / SPEED_STEP));
        int k = (int) slot;
        return row[k] + (slot - k) * (row[k + 1] - row[k]);
    }

    /** The ball speed that lands at the aim height, for this launch angle. */
    private double speedFor(double launchAngle) {
        int j = (int) Math.round((launchAngle - angle[0]) / (angle[1] - angle[0]));
        j = Math.max(0, Math.min(ANGLES - 1, j));
        for (int k = 0; k < FLIGHTS; k++) if (landsAt[j][k] >= AimSettings.aimUp) return SLOWEST + SPEED_STEP * k;
        return SLOWEST + SPEED_STEP * (FLIGHTS - 1);
    }

    /** Flies about 700 pretend balls. Takes a few hundredths of a second, and only when we've moved. */
    private void flyAll(double distance, double sideAngle) {
        if (Math.abs(distance - flownDistance) < 0.25 && Math.abs(sideAngle - flownSide) < 0.01) return;
        flownDistance = distance;
        flownSide = sideAngle;
        Hive hive = new Hive(Alliance.RED, HiveSide.REAR);
        BallFlight ball = new BallFlight();
        double across = Math.sin(sideAngle), out = Math.cos(sideAngle);
        double startX = hive.x + distance * across, startY = hive.yAt(AimSettings.aimUp) + distance * out;
        for (int j = 0; j < ANGLES; j++) {
            double[] bottom = new double[FLIGHTS], top = new double[FLIGHTS], side = new double[FLIGHTS];
            for (int k = 0; k < FLIGHTS; k++) {
                double speed = SLOWEST + SPEED_STEP * k, level = speed * Math.cos(angle[j]);
                boolean ok = ball.fly(startX, startY, AimSettings.exitHeight,
                        -level * across, -level * out, speed * Math.sin(angle[j]), hive);
                landsAt[j][k] = ok ? Math.max(-40, Math.min(60, ball.up)) : -40;
                bottom[k] = ok ? Hive.lowestUp(ball.roomBottom) : 0;
                top[k] = ok ? Hive.highestUp(ball.right, ball.roomTop) : 10;
                side[k] = !ok ? 9 : ball.right < 0 ? Hive.HALF_WIDTH - ball.roomLeft + ball.right : Hive.HALF_WIDTH - ball.roomRight - ball.right;
            }
            for (int k = 0; k < FLIGHTS; k++) {
                // Real shots scatter. A one percent faster ball lands this much higher, so that is how much speed scatter costs.
                double speed = SLOWEST + SPEED_STEP * k, up = landsAt[j][k];
                double perPercent = Math.abs(between(landsAt[j], speed * 1.01) - up);
                double spread = Math.hypot(1.5, perPercent * 130 * AimSettings.speedScatter);
                double low = Aimer.below((bottom[k] - up) / spread);
                double high = 1 - Aimer.below((top[k] - up) / spread);
                // From the side, a ball that's too fast or slow also drifts toward an edge. Those count as long or short.
                double wide = 1 - Aimer.below(side[k] / 1.7);
                double in = Math.max(0, 1 - low - high) * (1 - wide), lost = Math.max(0, 1 - low - high - in);
                if (up < AimSettings.aimUp) low += lost; else high += lost;
                double[] p = {in, low, high};                                   // in, short, long
                unsure[j][k] = 0;
                for (int s = 0; s < 3; s++) {
                    odds[s][j][k] = 0.01 + 0.97 * Math.max(0, Math.min(1, p[s]));
                    unsure[j][k] -= odds[s][j][k] * Math.log(odds[s][j][k]);
                }
            }
        }
    }

    private static double sq(double v) { return v * v; }
}
