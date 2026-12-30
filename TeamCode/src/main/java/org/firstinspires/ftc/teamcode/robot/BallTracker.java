package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;

/**
 * How many balls are on the robot. Balls in, minus shots out.
 *
 * The shot count is the one we trust, because a shot is easier to feel than a pickup. So:
 *   - If we shoot more than we thought we had, the intake missed one. We note it and carry on.
 *   - If we keep feeding and nothing comes out, the robot is empty no matter what we counted.
 *     That fixes any mistake at least once every time we shoot.
 *   - The driver can add or take away one with the D-pad.
 */
public final class BallTracker {
    private final ElapsedTime sinceProgress = new ElapsedTime();
    private int onBoard;
    private int takenIn;
    private int shots;
    private int missedByIntake;     // shots we didn't know we had
    private int surprises;          // the same, since we started feeding or got a ball
    private int extraCounted;       // balls we thought we had that never came out
    private boolean wasFeeding;
    private boolean empty;
    private boolean feltOne;        // a shot, since we started feeding

    /**
     * Call once per loop.
     *
     * @param cameIn       how many balls came in. Below 0 when CountCheck found out that we had fewer than we thought.
     * @param canFeelShots false if the shooter's encoder is dead. Then we can't tell when the last ball left, so wait
     *                     long enough for all four before calling it empty.
     * @param backingUp    the transfer is backing up to try the last balls again. So it isn't empty yet.
     */
    public void update(int cameIn, boolean ballWentOut, boolean feeding, boolean canFeelShots, boolean backingUp) {
        takenIn += cameIn;
        onBoard = Math.max(0, onBoard + cameIn);
        if (cameIn > 0) {
            empty = false;
            surprises = 0;
            sinceProgress.reset();      // it still has to get to the wheel
        }
        if (ballWentOut) {
            feltOne = true;
            shots++;
            if (onBoard > 0) onBoard--;
            else {
                missedByIntake++;
                surprises++;
            }
            // We never hold more than four. So after four we didn't know about, it isn't balls we're feeling. (That
            // happens when the shooter's numbers are off.) Don't let those keep the feeder running.
            if (surprises <= Settings.Counting.FULL) sinceProgress.reset();
        }
        if (feeding && !wasFeeding) {
            sinceProgress.reset();
            empty = false;
            feltOne = false;
            surprises = 0;
        }
        if (backingUp) sinceProgress.reset();
        double patience = Settings.Transfer.EMPTY_SECONDS;
        // We should have some, and haven't felt a single one leave. Maybe we just can't feel them, so give it longer.
        if (onBoard > 0 && !feltOne) patience *= 2;
        // We felt every one of them go.
        if (onBoard == 0 && feltOne && surprises == 0) patience = Settings.Transfer.EMPTY_SECONDS_SURE;
        if (!canFeelShots) patience = Settings.Transfer.EMPTY_SECONDS_BLIND;
        if (feeding && sinceProgress.seconds() > patience) {
            extraCounted += onBoard;
            onBoard = 0;
            empty = true;
        }
        wasFeeding = feeding;
    }

    /** A ball went out and we didn't feel it. */
    public void addShotWeMissed() {
        shots++;
        onBoard = Math.max(0, onBoard - 1);
    }

    public void correct(int change) {
        onBoard = Math.max(0, onBoard + change);
    }

    public void setOnBoard(int count) {
        onBoard = Math.max(0, count);
    }

    public int getOnBoard() {
        return onBoard;
    }

    public boolean isFull() {
        return onBoard >= Settings.Counting.FULL;
    }

    /** True once we've been feeding for a while and nothing came out. */
    public boolean isEmpty() {
        return empty;
    }

    public int getTakenIn() {
        return takenIn;
    }

    public int getShots() {
        return shots;
    }

    /** Do the two counters agree? For the Driver Station and the test programs. */
    public String compare() {
        if (missedByIntake == 0 && extraCounted == 0) return "Counters agree";
        return "Intake missed " + missedByIntake + ", counted " + extraCounted + " extra";
    }
}
