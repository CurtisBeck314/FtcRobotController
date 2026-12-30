package org.firstinspires.ftc.teamcode.telemetry;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;

/**
 * Writes one line for every ball that leaves the robot: how fast the wheel was going, how far it
 * dropped, where the robot was and how it was moving. The video tracker matches these lines to
 * the balls it sees, and the aiming code learns from the two together.
 *
 * The wheel slows down when a ball goes through, and the shot counter notices a moment later. So
 * when the count goes up, we look back to the top of the hill just before the dip. That is the
 * moment the ball left. Then we watch a little longer for the bottom of the dip.
 *
 * This runs on the recorder's thread, so it never slows the robot. The columns were agreed with
 * the aiming code: see ROBOT_SHOTS_FORMAT.md in the project files. Units here are inches, seconds, RADIANS and RPM.
 */
final class ShotLog {
    private static final String HEADER = "shot,time,ball,robot_x,robot_y,robot_heading,"
            + "robot_vx,robot_vy,robot_omega,turret_angle,turret_rate,wheel_target_rpm,wheel_rpm,"
            + "wheel_rpm_low,battery_v,shooter_power,hood,pose_good,mode,note,"
            + "wheel_rpm_after,transfer_power,since_last\n";

    /** How far back to look for the top of the hill, in seconds. */
    private static final double LOOK_BACK = 0.3;
    /** How long after the ball leaves to look for the bottom of the dip, in seconds. */
    private static final double WATCH = 0.2;
    /** If nothing was clearly faster for this long before a spot, that spot is the top. Seconds. */
    private static final double STEADY = 0.05;
    /** Speed readings jump around by about this much (RPM), so closer than this is a tie. */
    private static final double NOISE = 30;
    /** How many loops to remember. Has to cover LOOK_BACK plus WATCH. */
    private static final int KEEP = 256;

    private static final int T = Columns.indexOf("t_s");
    private static final int RPM = Columns.indexOf("rpm");
    private static final int RAW = Columns.indexOf("rpm_raw");
    private static final int SHOTS = Columns.indexOf("shot_count");
    private static final int LAST_SHOT = Columns.indexOf("last_shot_s");
    private static final int MODE = 2; // mode and note are third and fourth in Columns.WORDS
    private static final int NOTE = 3;

    private final File path;
    private final StringBuilder line = new StringBuilder(256);
    private FileOutputStream file;
    private BufferedWriter writer;

    private final double[][] past = new double[KEEP][Columns.NUMBERS.length];
    private long seen = 0;
    private double shotsSoFar = Double.NaN;
    private double ballBefore = Double.NaN; // when the ball before this one left
    private double lastShotSoFar = Double.NaN;
    private final String[] wordsBefore = {"", ""};

    // The shot we are watching. Its line gets written when the watching time is over.
    private boolean watching = false;
    private double firstNumber; // the same as lastNumber, unless two balls were counted at once
    private double lastNumber;
    private double[] atShot;
    private double countedAt = Double.NaN; // when the ball before this one got counted
    private String mode;
    private String note;

    ShotLog(File path) {
        this.path = path;
    }

    /** Call for every row, in order. */
    void look(RowQueue.Row row) {
        double[] now = row.numbers;
        System.arraycopy(now, 0, past[(int) (seen % KEEP)], 0, now.length);
        seen++;

        if (Double.isNaN(shotsSoFar)) shotsSoFar = now[SHOTS];
        if (now[SHOTS] > shotsSoFar) {
            // Sometimes nobody felt the ball leave, and the robot only works out later when that was. Then go by what it says.
            boolean late = now[LAST_SHOT] != lastShotSoFar && now[LAST_SHOT] > 0 && now[T] - now[LAST_SHOT] > LOOK_BACK;
            double[] top = late ? rowAt(now[LAST_SHOT], now) : topOfHill(now);
            countedAt = now[T];
            if (watching) writeShot(top[T]); // the ball before this one stops where this one starts
            watching = true;
            atShot = top.clone();
            firstNumber = shotsSoFar + 1;
            lastNumber = now[SHOTS];
            mode = late ? row.words[MODE] : wordsBefore[0]; // what it said just before the shot, not after
            note = late ? row.words[NOTE] : wordsBefore[1];
        } else if (watching && now[T] - atShot[T] > WATCH) {
            writeShot(now[T]);
        }
        shotsSoFar = now[SHOTS];
        lastShotSoFar = now[LAST_SHOT];
        wordsBefore[0] = row.words[MODE];
        wordsBefore[1] = row.words[NOTE];
    }

    /** The first loop we still remember at or after this time. */
    private double[] rowAt(double time, double[] now) {
        double[] found = now;
        for (long i = seen - 2; i >= 0 && i > seen - KEEP; i--) {
            double[] earlier = past[(int) (i % KEEP)];
            if (earlier[T] < time) break;
            found = earlier;
        }
        return found;
    }

    /** Walks back in time from the dip we are in now to the last moment before it started. */
    private double[] topOfHill(double[] now) {
        double[] top = now;
        for (long i = seen - 2; i >= 0 && i > seen - KEEP; i--) {
            double[] earlier = past[(int) (i % KEEP)];
            if (now[T] - earlier[T] > LOOK_BACK || earlier[T] <= countedAt) break; // not past the ball before this one
            if (top != now && top[T] - earlier[T] > STEADY) break; // it was steady before the dip
            if (earlier[RPM] > top[RPM] + NOISE) top = earlier; // still walking up the hill
        }
        return top;
    }

    /** The slowest the wheel got after the ball left. Only looks at times before "end". */
    private double lowest(double end) {
        double low = atShot[RAW];
        for (long i = Math.max(0, seen - KEEP); i < seen; i++) {
            double[] row = past[(int) (i % KEEP)];
            boolean soonAfter = row[T] > atShot[T] && row[T] <= atShot[T] + WATCH;
            if (soonAfter && row[T] < end) low = Math.min(low, row[RAW]);
        }
        return low;
    }

    /** One line for each ball, so the line numbers match the video. */
    private void writeShot(double end) {
        watching = false;
        double low = lowest(end);
        double after = Double.NaN; // how fast the wheel was going when we stopped watching: did it get its speed back?
        for (long i = Math.max(0, seen - KEEP); i < seen; i++) {
            double[] row = past[(int) (i % KEEP)];
            if (row[T] > atShot[T] && row[T] <= atShot[T] + WATCH && row[T] <= end) after = row[RPM];
        }
        try {
            if (writer == null) {
                file = new FileOutputStream(path);
                writer = new BufferedWriter(new OutputStreamWriter(file, StandardCharsets.UTF_8));
                writer.append(HEADER);
            }
            for (double number = firstNumber; number <= lastNumber; number++) {
                fillLine(number, low);
                line.setLength(line.length() - 1); // its line ending, because there's more
                line.append(',');
                add(after, 1);
                add("transfer_power", 2);
                TextTools.addNumber(line, number == firstNumber ? atShot[T] - ballBefore : 0, 3);
                line.append('\n');
                writer.append(line);
            }
            ballBefore = atShot[T];
            writer.flush();        // shots are rare, so save each one right away
            file.getFD().sync();   // and make sure it survives somebody switching the robot off
        } catch (IOException e) {
            // The main log still has everything this file would have held.
        }
    }

    private void fillLine(double number, double low) {
        line.setLength(0);
        add(number, 0);
        add(atShot[T], 4);
        line.append(','); // which kind of ball: the video fills this in
        add("x_in", 2);
        add("y_in", 2);
        addRadians("heading_deg");
        add("vx_ips", 2);
        add("vy_ips", 2);
        addRadians("turn_dps");
        addRadians("turret_deg");
        addRadians("turret_dps");
        add("rpm_target", 1);
        add(atShot[RPM], 1);
        add(low, 1);
        add("battery_v", 2);
        add("shooter_power", 3);
        add("hood", 3);
        add("pose_good", 0);
        line.append(noCommas(mode)).append(',').append(noCommas(note)).append('\n');
    }

    private void add(double value, int digits) {
        TextTools.addNumber(line, value, digits);
        line.append(',');
    }

    private void add(String column, int digits) {
        add(atShot[Columns.indexOf(column)], digits);
    }

    private void addRadians(String column) {
        add(Math.toRadians(atShot[Columns.indexOf(column)]), 5);
    }

    private static String noCommas(String words) {
        return words == null ? "" : words.replaceAll("[,\"\\s]+", " ").trim();
    }

    void close() {
        try {
            if (watching) writeShot(Double.MAX_VALUE);
            if (writer != null) writer.close();
        } catch (IOException e) {
            // Every shot was already saved as it happened.
        }
        writer = null;
    }
}
