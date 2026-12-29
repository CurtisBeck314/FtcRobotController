package org.firstinspires.ftc.teamcode.telemetry;

import java.util.Locale;

/**
 * Finds out what is slowing the robot's loop down.
 *
 * How to use it in the main loop:
 *   timer.loopStart();
 *   readSensors();      timer.did("sensors");
 *   drive();            timer.did("drive");
 *   shooter();          timer.did("shooter");
 *
 * "did" writes down how long it has been since the last one, so put it right after the work.
 * Asking the clock costs well under a thousandth of a millisecond, so it is fine to leave in.
 *
 * The answer shows up on the live page and in report(). Look for the biggest "usual" number to
 * make every loop faster, and the biggest "worst" number to find what causes a hiccup.
 */
public final class LoopTimer {
    private static final int MOST_PARTS = 24;
    /** Each box in the tally covers a twentieth of a millisecond, up to 100 ms. */
    private static final int BOXES = 2000;
    private static final double BOX_MS = 0.05;

    private final String[] names = new String[MOST_PARTS];
    private final double[] totalMs = new double[MOST_PARTS];
    private final double[] worstMs = new double[MOST_PARTS];
    private final long[] times = new long[MOST_PARTS];
    private final int[][] tally = new int[MOST_PARTS][BOXES + 1];
    private volatile int parts = 1;

    private long loopBegan = 0;
    private long lastMark = 0;

    public LoopTimer() {
        names[0] = "whole loop";
    }

    /** Call this first in every loop. It also measures the whole loop before it. */
    public void loopStart() {
        long now = System.nanoTime();
        if (loopBegan != 0) record(0, (now - loopBegan) / 1e6);
        loopBegan = now;
        lastMark = now;
    }

    /** Call this right after a piece of work, with a short name for it. */
    public void did(String name) {
        long now = System.nanoTime();
        if (loopBegan == 0) return; // loopStart() hasn't been called, so there is nothing to time
        int part = find(name);
        if (part > 0) record(part, (now - lastMark) / 1e6);
        lastMark = now;
    }

    private int find(String name) {
        if (name == null) name = "no name";
        int count = parts;
        for (int i = 1; i < count; i++) {
            if (names[i].equals(name)) return i;
        }
        if (count == MOST_PARTS) return -1;
        names[count] = name;
        parts = count + 1;
        return count;
    }

    private void record(int part, double ms) {
        totalMs[part] += ms;
        times[part]++;
        if (ms > worstMs[part]) worstMs[part] = ms;
        tally[part][(int) Math.min(ms / BOX_MS, BOXES)]++;
    }

    /** How many different pieces of work have been timed. Number 0 is always the whole loop. */
    public int parts() {
        return parts;
    }

    public String name(int part) {
        return names[part];
    }

    public double averageMs(int part) {
        return times[part] == 0 ? 0 : totalMs[part] / times[part];
    }

    public double worstMs(int part) {
        return worstMs[part];
    }

    /**
     * The time that this share of loops beat. slowerThan(0, 0.5) is the usual loop, and
     * slowerThan(0, 0.99) is the slow one out of a hundred.
     */
    public double slowerThan(int part, double share) {
        long wanted = (long) Math.ceil(times[part] * share);
        long soFar = 0;
        for (int box = 0; box <= BOXES; box++) {
            soFar += tally[part][box];
            if (soFar >= wanted && soFar > 0) return Math.min((box + 1) * BOX_MS, worstMs[part]);
        }
        return 0;
    }

    /** One line for each piece of work, for the Driver Station screen. */
    public String report() {
        StringBuilder text = new StringBuilder();
        for (int i = 0; i < parts; i++) {
            text.append(String.format(Locale.US, "%s: usual %.2f ms, slow 1 in 100 %.2f, worst %.1f%n",
                    names[i], slowerThan(i, 0.5), slowerThan(i, 0.99), worstMs[i]));
        }
        return text.toString();
    }

    /** Start counting again from nothing. Handy right after INIT, which is always slow. */
    public void reset() {
        for (int i = 0; i < MOST_PARTS; i++) {
            totalMs[i] = 0;
            worstMs[i] = 0;
            times[i] = 0;
            java.util.Arrays.fill(tally[i], 0);
        }
        loopBegan = 0;
    }
}
