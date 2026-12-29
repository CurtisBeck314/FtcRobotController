package org.firstinspires.ftc.teamcode.aim;

import org.firstinspires.ftc.teamcode.shared.Pose;

import java.util.Locale;

/**
 * Three tests that find out how good the odometry pods are, and fix the numbers that make them wrong.
 * Do them in this order. They are parts 3, 4 and 5 of "5 Position Check".
 *
 *   1. SPIN test   finds where the pods really are on the robot (the two "offsets").
 *   2. TURN test   finds whether ten full turns read as exactly ten full turns.
 *   3. DRIFT test  drive a pretend match, come back to the same corner, and see how far off the numbers are.
 */
public final class OdometryCheck {
    private OdometryCheck() { }

    /**
     * SPIN test. Spin slowly on the spot for a few turns and add() the Pinpoint's position every loop.
     * If the offsets are right the numbers stay still. If they are wrong the numbers draw a circle,
     * and the circle's size and direction tell us exactly how wrong.
     */
    public static class Spin {
        // Running totals for a least-squares circle fit.
        private double n, sumC, sumS, sumX, sumY, sumXCYS, sumYCXS;
        private double lowest = Double.MAX_VALUE, highest = -Double.MAX_VALUE;

        public void add(Pose raw) {
            double c = Math.cos(raw.heading), s = Math.sin(raw.heading);
            n++;
            sumC += c;
            sumS += s;
            sumX += raw.x;
            sumY += raw.y;
            sumXCYS += raw.x * c + raw.y * s;
            sumYCXS += raw.y * c - raw.x * s;
            lowest = Math.min(lowest, raw.heading);
            highest = Math.max(highest, raw.heading);
        }

        public double turns() {
            return n == 0 ? 0 : (highest - lowest) / (2 * Math.PI);
        }

        /** True once it has turned far enough to trust. Two whole turns or more. */
        public boolean ready() { return turns() >= 2; }

        /** {inches, inches}: how far the tracked point is from the robot's centre: forward, left. */
        public double[] trackedPoint() {
            if (turns() < 0.5) return new double[]{0, 0};              // not enough to go on yet
            // Model: x = cx + f cos - l sin,  y = cy + f sin + l cos.  Solve for f and l.
            double under = n - (sumC * sumC + sumS * sumS) / n;
            double f = (sumXCYS - (sumX * sumC + sumY * sumS) / n) / under;
            double l = (sumYCXS - (sumY * sumC - sumX * sumS) / n) / under;
            return new double[]{f, l};
        }

        /** New value for the Pinpoint's X offset: how far LEFT of centre the forward pod is. Inches. */
        public double newXOffset(double oldXOffset) {
            return oldXOffset + trackedPoint()[1];
        }

        /** New value for the Pinpoint's Y offset: how far FORWARD of centre the sideways pod is. Inches. */
        public double newYOffset(double oldYOffset) {
            return oldYOffset + trackedPoint()[0];
        }
    }

    /**
     * TURN test. Square the robot to a wall, turn it a whole number of turns, square it to the same wall again.
     * Returns the new yaw scale. scaleNow is the one the Pinpoint used during the test (it can tell you: getYawScalar()).
     * Works for turns either way. Returns scaleNow unchanged if the robot didn't really turn.
     */
    public static double headingScale(double headingBefore, double headingAfter, int wholeTurns, double scaleNow) {
        double read = Math.abs(headingAfter - headingBefore), real = Math.abs(wholeTurns) * 2 * Math.PI;
        if (!(read > 0.8 * real) || !(read < 1.2 * real)) return scaleNow;
        return scaleNow * real / read;
    }

    /** Same, when the scale in use was 1. */
    public static double headingScale(double headingBefore, double headingAfter, int wholeTurns) {
        return headingScale(headingBefore, headingAfter, wholeTurns, 1);
    }

    /** DRIFT test. Start and finish pushed into the same corner. The difference is all error. */
    public static class Drift {
        private Pose start, last;
        private double startTime, lastTime;
        private double inches, turning;

        public void begin(double time, Pose pose) {
            start = last = pose;
            startTime = lastTime = time;
            inches = turning = 0;
        }

        public void add(double time, Pose pose) {
            if (last == null) begin(time, pose);
            inches += pose.distanceTo(last);
            turning += Math.abs(pose.heading - last.heading);
            last = pose;
            lastTime = time;
        }

        public double seconds() { return lastTime - startTime; }
        public double inchesDriven() { return inches; }
        public double turnsMade() { return turning / (2 * Math.PI); }
        /** How far off the position is now, inches. Only true when the robot is back in the corner. */
        public double inchesOff() { return last == null ? 0 : last.distanceTo(start); }
        public double degreesOff() { return last == null ? 0 : Math.toDegrees(Pose.wrap(last.heading - start.heading)); }

        /** The result in words, for the Driver Station. */
        public String report() {
            if (last == null) return "Not started yet.";
            double off = inchesOff(), turned = Math.abs(degreesOff());
            String grade = off <= 1.0 && turned <= 1.0 ? "GREAT. Aim from anywhere all match."
                    : off <= 3.0 && turned <= 2.0 ? "GOOD. Shots still go in. Reset in a corner if you get the chance."
                    : "NOT YET. Redo the spin and turn tests, and check the pods press on the floor.";
            return String.format(Locale.US,
                    "Off by %.2f in and %.2f deg after %.0f s, %.0f in driven, %.1f turns.\n%s",
                    off, degreesOff(), seconds(), inches, turnsMade(), grade);
        }
    }
}
