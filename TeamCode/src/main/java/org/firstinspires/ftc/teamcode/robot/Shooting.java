package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;

/**
 * Decides when to push balls into the shooter.
 *
 * States:
 *   OFF       not shooting
 *   GET_READY waiting for the wheel speed and the turret
 *   FEED      pushing balls in (Robot opens the trigger first, and the transfer waits for that)
 *   TIP_PAUSE we think that ball tipped the hive, so wait for it to stop moving
 *   DONE      nothing left to shoot. Starts over if the intake gets another ball.
 */
public final class Shooting {
    public enum State { OFF, GET_READY, FEED, TIP_PAUSE, DONE }

    /**
     * FAST: once ready, push all the balls in without stopping. (With Settings.Transfer.FULL_PUSH they all do that, as long as
     *       the aim stays good. The balls need each other to get across the gaps between the rollers.)
     * SURE: only shoot when the aim says it's a good shot, and check again before every ball.
     * ALWAYS: shoot from anywhere. If it's close but can't get perfect in a second and a half, shoot anyway. After
     *         that it only waits a moment between balls, because waiting longer didn't help the first time.
     */
    public enum Style { FAST, SURE, ALWAYS }

    private static final double LONGEST_WAIT = 1.5;
    private static final double NEXT_WAIT = 0.3;        // long enough for the wheel to get its speed back

    private final ElapsedTime inState = new ElapsedTime();
    private final ElapsedTime sinceHopeless = new ElapsedTime();
    private State state = State.OFF;
    private boolean gaveUp;         // we waited for perfect and it never came
    private String note = "";

    public void stop() {
        goTo(State.OFF);
        gaveUp = false;
        note = "";
    }

    /**
     * Call once per loop while a shooting mode is on.
     *
     * @param ready     the wheel and turret are ready
     * @param confident the aim thinks this shot goes in
     * @param close     not perfect, but close enough that it could go in
     * @param shot      a ball went out on this loop
     * @param empty     we've been feeding and nothing is coming out
     * @param gotMore   a new ball just came in
     * @param tipped    the last shot should have tipped the hive
     * @param mayStart  false to get everything ready, but not start to push yet
     * @param pointed   it points at the hive, whatever the wheel does
     */
    public void update(Style style, boolean mayStart, boolean ready, boolean confident, boolean close, String reason,
                       boolean shot, boolean empty, boolean gotMore, boolean tipped, boolean pointed) {
        boolean allowed = confident || (close && style != Style.SURE);
        if (!close || state != State.GET_READY) sinceHopeless.reset();
        switch (state) {
            case OFF:
                goTo(State.GET_READY);
                note = "Getting ready";
                break;

            case GET_READY:
                boolean waitedLongEnough = style != Style.SURE && sinceHopeless.seconds() > (gaveUp ? NEXT_WAIT : LONGEST_WAIT);
                if (mayStart && allowed && (ready || waitedLongEnough)) {
                    gaveUp = !ready;
                    goTo(State.FEED);
                } else note = allowed ? "Getting ready" : reason;
                break;

            case FEED:
                note = "Shooting";
                boolean fullPush = Settings.Transfer.FULL_PUSH;     // then never stop in the middle of a burst for the wheel's speed
                if (tipped && !fullPush) goTo(State.TIP_PAUSE);
                else if (empty) goTo(State.DONE);
                // Every ball slows the wheel down, and right after one it's too fast for a moment. In a full push that's normal.
                else if (!allowed && (!fullPush || !pointed || inState.seconds() > FINISH_PUSH_SECONDS)) goTo(State.GET_READY);
                else if (fullPush) break;
                else if (style != Style.FAST && shot && !ready) goTo(State.GET_READY);
                else if (style == Style.SURE && !ready) goTo(State.GET_READY);
                break;

            case TIP_PAUSE:
                note = "Letting the hive tip";
                if (inState.seconds() > Settings.Field.TIP_PAUSE_SECONDS) goTo(State.GET_READY);
                break;

            case DONE:
                note = "Empty";
                if (gotMore) goTo(State.GET_READY);
                break;
        }
    }

    /** A full push takes about half a second. So for this long it goes on, whatever the wheel's speed does. */
    private static final double FINISH_PUSH_SECONDS = 1.0;

    private void goTo(State next) {
        if (next == state) return;
        state = next;
        inState.reset();
    }

    public State getState() {
        return state;
    }

    public boolean isFeeding() {
        return state == State.FEED;
    }

    public boolean isDone() {
        return state == State.DONE;
    }

    /** True from the moment somebody asks to shoot until they stop asking, or there's nothing left to shoot. */
    public boolean isOn() {
        return state != State.OFF && state != State.DONE;
    }

    /** What it's doing or waiting for, in plain words. */
    public String getNote() {
        return note;
    }
}
