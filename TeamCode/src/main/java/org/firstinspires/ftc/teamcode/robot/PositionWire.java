package org.firstinspires.ftc.teamcode.robot;

/**
 * Reads the position wire of an Axon servo (the fourth wire, plugged into an ANALOG socket of a hub).
 *
 * The wire says 0 to 3.3 volts for one turn of the servo, and then it starts over at 0. So by itself it can't tell the first turn
 * from the second one. This adds the turns up, so getDegrees() keeps going past 360. It starts at 0 wherever the servo is
 * the first time we look.
 */
public final class PositionWire {
    public static final double FULL_TURN_VOLTS = 3.3;
    /** No servo turns faster than this, in degrees per second. */
    private static final double FASTEST = 900;
    private static final double BAD_SECONDS = 0.1;

    private double volts = Double.NaN;
    private double firstVolts = Double.NaN;
    private double degrees;
    private double badFor;
    private int jumps;

    /**
     * @param newVolts what the hub says now
     * @param seconds  time since the last call
     */
    public void look(double newVolts, double seconds) {
        if (Double.isNaN(volts)) {
            volts = firstVolts = newVolts;
            return;
        }
        // 3.3 volts and 0 volts are the same place, so going past there isn't a big change.
        double change = newVolts - volts;
        change -= FULL_TURN_VOLTS * Math.rint(change / FULL_TURN_VOLTS);
        double turned = change / FULL_TURN_VOLTS * 360;
        // Right where 3.3 turns into 0, the hub can catch it halfway and read anything. So we skip a jump that no servo can make,
        // and look again. If it stays there, the wire is loose or it isn't a servo.
        badFor += seconds;
        if (Math.abs(turned) > 10 + FASTEST * badFor) {
            if (badFor < BAD_SECONDS) return;
            jumps++;
        }
        badFor = 0;
        volts = newVolts;
        degrees += turned;
    }

    /** How far the servo has turned since the first look. */
    public double getDegrees() {
        return degrees;
    }

    public double getVolts() {
        return volts;
    }

    /** What it said at the first look. */
    public double getFirstVolts() {
        return firstVolts;
    }

    /** How many times it jumped farther than a servo can turn. More than 0: don't believe getDegrees(). */
    public int getJumps() {
        return jumps;
    }
}
