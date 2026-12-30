package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;

/**
 * Gets the last balls out. The rollers have gaps where nothing touches a ball. The first balls get pushed across by the ones
 * behind them, but the last ones have nobody behind them, so they can stop in a gap.
 *
 * So when we're feeding, we should still have a ball, and nothing came out for a moment: run the transfer backward for a
 * moment, so a roller gets hold of the ball again, and then push at full power. "Feed Study" finds out how long to back up.
 *
 * Settings.Transfer.BACK_UP_TRIES = 0 turns this off.
 */
final class BackUp {
    private final ElapsedTime sinceProgress = new ElapsedTime();
    private final ElapsedTime sinceStart = new ElapsedTime();
    private boolean backingUp;
    private boolean firstIsOut;
    private int tries;

    /**
     * Call once per loop.
     *
     * @param feeding  we want to push balls into the wheel, and the trigger is open
     * @param onBoard  how many balls we think are left
     * @param progress a ball just went out, or a new one came in
     */
    void update(boolean feeding, int onBoard, boolean progress) {
        if (progress || !feeding) {
            sinceProgress.reset();
            firstIsOut = feeding;
            tries = 0;
            backingUp = false;
            return;
        }
        if (backingUp) {
            sinceProgress.reset();
            if (sinceStart.seconds() > Settings.Transfer.BACK_UP_SECONDS) backingUp = false;
        } else if (onBoard > 0 && tries < Settings.Transfer.BACK_UP_TRIES && sinceProgress.seconds() > patience()) {
            backingUp = true;
            tries++;
            sinceStart.reset();
        }
    }

    /** The first ball may still have to climb all the way up, so it gets twice as long. */
    private double patience() {
        return Settings.Transfer.BACK_UP_AFTER * (firstIsOut || tries > 0 ? 1 : 2);
    }

    boolean isBackingUp() {
        return backingUp;
    }

    /** The intake is much faster than the transfer, so it only backs up for the first part. */
    boolean isIntakeBackingUp() {
        return backingUp && sinceStart.seconds() < Settings.Transfer.BACK_UP_INTAKE_SECONDS;
    }
}
