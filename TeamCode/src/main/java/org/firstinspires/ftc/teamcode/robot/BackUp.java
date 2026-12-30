package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;

/**
 * Gets the last balls out. The rollers have gaps where nothing touches a ball. The first balls get pushed across by the ones
 * behind them, but the last ones have nobody behind them, so they can stop in a gap.
 *
 * So when we're pushing, we should still have a ball, and nothing came out for a moment: run the transfer backward for a
 * moment, so a roller gets hold of the ball again, and then push at full power. Every try backs up twice as long as the one
 * before. The intake helps, so the balls behind it get a run-up. (Not the first time if it's the last one: on the real robot the
 * transfer alone was enough then.)
 *
 * Settings.Transfer.BACK_UP_TRIES = 0 turns this off.
 */
final class BackUp {
    private final ElapsedTime sinceProgress = new ElapsedTime();
    private final ElapsedTime sinceStart = new ElapsedTime();
    private boolean backingUp;
    private int tries;
    private boolean lastBall;

    /**
     * Call once per loop.
     *
     * @param feeding  we want to push balls into the wheel, and the trigger is open
     * @param onBoard  how many balls we think are left
     * @param oneIsOut a ball already went out since we started feeding
     * @param progress a ball just went out, or a new one came in, or the intake doesn't push yet
     */
    void update(boolean feeding, int onBoard, boolean oneIsOut, boolean progress) {
        if (progress || !feeding) {
            sinceProgress.reset();
            tries = 0;
            backingUp = false;
            return;
        }
        // The first ball has to start from standing still, so give it longer.
        double patience = Settings.Transfer.BACK_UP_AFTER * (oneIsOut ? 1 : 1.5);
        if (backingUp) {
            sinceProgress.reset();
            if (sinceStart.seconds() > Settings.Transfer.BACK_UP_SECONDS * longer()) backingUp = false;
        } else if (onBoard > 0 && tries < Settings.Transfer.BACK_UP_TRIES && sinceProgress.seconds() > patience) {
            backingUp = true;
            tries++;
            lastBall = onBoard == 1;
            sinceStart.reset();
        }
    }

    /** 1, then 2, then 4. */
    private double longer() {
        return Math.pow(2, tries - 1);
    }

    boolean isBackingUp() {
        return backingUp;
    }

    /** The intake is fast, so it only backs up for the first part, and never longer. Otherwise a ball falls out the front. */
    boolean isIntakeBackingUp() {
        return backingUp && (tries > 1 || !lastBall) && sinceStart.seconds() < Settings.Transfer.BACK_UP_INTAKE_SECONDS;
    }
}
