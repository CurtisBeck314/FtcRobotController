package org.firstinspires.ftc.teamcode.telemetry;

import java.util.Arrays;

/**
 * Keeps the last 30 seconds or so in memory, so the live page can draw charts.
 * The recorder thread adds to it and the web page reads it. The robot's main loop never touches it.
 */
final class RecentRows {
    private static final int KEEP = 3000;

    private final double[][] numbers = new double[KEEP][Columns.NUMBERS.length];
    private String[] newestWords = new String[Columns.WORDS.length];
    private long count = 0; // how many rows have ever been added
    private long changedAt = 0;

    synchronized void add(RowQueue.Row row) {
        System.arraycopy(row.numbers, 0, numbers[(int) (count % KEEP)], 0, row.numbers.length);
        newestWords = Arrays.copyOf(row.words, row.words.length);
        count++;
        changedAt = System.nanoTime();
    }

    synchronized long count() {
        return count;
    }

    /** How long since a row last arrived, in seconds. A big number means nothing is running. */
    synchronized double secondsSinceLast() {
        return count == 0 ? 1e6 : (System.nanoTime() - changedAt) / 1e9;
    }

    synchronized double[] newestNumbers() {
        if (count == 0) return null;
        return numbers[(int) ((count - 1) % KEEP)].clone();
    }

    synchronized String[] newestWords() {
        return newestWords.clone();
    }

    /**
     * The rows after row number "after", oldest first. If that is more than "most" rows, it skips
     * evenly through them so the page still sees the whole stretch of time.
     */
    synchronized double[][] after(long after, int most) {
        long first = Math.max(Math.max(after, 0), count - KEEP);
        if (first >= count) return new double[0][];
        int waiting = (int) (count - first);
        int step = Math.max(1, (waiting + most - 1) / most);
        int howMany = (waiting + step - 1) / step;
        double[][] out = new double[howMany][];
        for (int i = 0; i < howMany; i++) {
            // count back from the newest so the newest row is always included
            long index = count - 1 - (long) (howMany - 1 - i) * step;
            out[i] = numbers[(int) (index % KEEP)].clone();
        }
        return out;
    }
}
