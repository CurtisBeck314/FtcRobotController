package org.firstinspires.ftc.teamcode.telemetry;

import org.firstinspires.ftc.teamcode.shared.Snapshot;

/**
 * A waiting line between the robot's main loop and the thread that saves files.
 *
 * The main loop drops a row in and leaves right away. The saving thread picks rows up when it
 * has time. Every row is made once, at the start, and used over and over, so the loop never makes
 * garbage for Java to clean up (cleaning up garbage is one of the things that causes slow loops).
 *
 * If the saving thread ever falls 10 seconds behind, new rows are thrown away and counted. The
 * robot never waits for the log.
 *
 * Only one thread may add and only one thread may take. That is what makes it safe with no locks.
 */
final class RowQueue {
    /** One loop's worth of data. */
    static final class Row {
        final double[] numbers = new double[Columns.NUMBERS.length];
        final String[] words = new String[Columns.WORDS.length];
    }

    private static final int SIZE = 1024; // about 10 seconds at 100 loops a second

    private final Row[] rows = new Row[SIZE];
    private volatile long added = 0;
    private volatile long taken = 0;
    private volatile long thrownAway = 0;

    RowQueue() {
        for (int i = 0; i < SIZE; i++) rows[i] = new Row();
    }

    /** Main loop only. Copies the snapshot in. Takes a few thousandths of a millisecond. */
    void add(Snapshot now) {
        long next = added;
        if (next - taken >= SIZE) {
            thrownAway = thrownAway + 1;
            return;
        }
        Row row = rows[(int) (next % SIZE)];
        for (int i = 0; i < row.numbers.length; i++) {
            row.numbers[i] = Columns.NUMBERS[i].from.get(now);
        }
        for (int i = 0; i < row.words.length; i++) {
            row.words[i] = Columns.WORDS[i].from.get(now);
        }
        added = next + 1; // this line is what hands the row over, so it has to come last
    }

    /** Saving thread only. The oldest waiting row, or null if there isn't one. */
    Row oldest() {
        return taken < added ? rows[(int) (taken % SIZE)] : null;
    }

    /** Saving thread only. Call this when finished with the row from oldest(). */
    void done() {
        taken = taken + 1;
    }

    long thrownAway() {
        return thrownAway;
    }
}
