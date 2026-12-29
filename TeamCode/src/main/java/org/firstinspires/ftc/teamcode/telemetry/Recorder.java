package org.firstinspires.ftc.teamcode.telemetry;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.Arrays;
import java.util.Date;
import java.util.Locale;
import java.util.regex.Pattern;

/**
 * Saves one run to files, on its own low-priority thread, so the robot's main loop never waits.
 *
 * Each run makes two files on the Control Hub, in /sdcard/FIRST/livedata/ :
 *   0042_2026-12-29_10-45-03_TeleOp.csv        every loop, one line per loop
 *   0042_2026-12-29_10-45-03_TeleOp_robot_shots.csv  one line per ball shot (only if there were any)
 * The number at the front goes up by one every run, so the newest run always has the biggest
 * number, even if the hub's clock is wrong. Both files open in Excel or Google Sheets.
 */
final class Recorder implements Runnable {
    /** When the saved runs add up to more than this, the oldest ones are deleted. */
    private static final long KEEP_BYTES = 400L * 1000 * 1000;
    /** They also get deleted when the hub has less room than this left, or it couldn't save anything. */
    private static final long KEEP_FREE = 100L * 1000 * 1000;
    /** What our own file names look like. We never touch a file that doesn't match this. */
    private static final Pattern OURS =
            Pattern.compile("\\d{4,}_\\d{4}-\\d\\d-\\d\\d_\\d\\d-\\d\\d-\\d\\d_.*\\.csv");

    private final RowQueue queue;
    private final RecentRows recent;
    private final File folder;
    private final String programName;
    private final boolean saveToFile;

    private volatile boolean stopping = false;
    private volatile boolean finished = false;
    private volatile String problem = "";
    private volatile String fileName = "";

    private FileOutputStream file;
    private BufferedWriter writer;
    private ShotLog shotLog;
    private final StringBuilder line = new StringBuilder(1024);

    Recorder(RowQueue queue, RecentRows recent, File folder, String programName, boolean saveToFile) {
        this.queue = queue;
        this.recent = recent;
        this.folder = folder;
        this.programName = programName;
        this.saveToFile = saveToFile;
    }

    void begin() {
        Thread thread = new Thread(this, "live data recorder");
        thread.setPriority(Thread.MIN_PRIORITY); // the robot's own work always goes first
        thread.setDaemon(true);
        thread.start();
    }

    /** Asks the thread to save what is left and close the files. Doesn't wait for it. */
    void finish() {
        stopping = true;
    }

    boolean isFinished() {
        return finished;
    }

    /** What went wrong with saving, in plain words, or "" if nothing did. */
    String problem() {
        return problem;
    }

    String fileName() {
        return fileName;
    }

    @Override
    public void run() {
        try {
            if (saveToFile) {
                try {
                    openFiles();
                } catch (IOException | RuntimeException e) {
                    stopSaving(e); // but keep going, so the live page still works
                }
            }
            long lastFlush = System.nanoTime();
            long lastSync = lastFlush;
            while (true) {
                boolean lastTime = stopping; // read this first, so nothing added before it is missed
                saveWaitingRows();
                long now = System.nanoTime();
                if (now - lastFlush > 500_000_000L) {
                    lastFlush = now;
                    flush();
                }
                if (now - lastSync > 5_000_000_000L) {
                    lastSync = now;
                    sync(); // survives someone switching the robot off
                }
                if (lastTime) break;
                Thread.sleep(20);
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        } catch (Exception e) {
            // Never let the log stop the robot. Say what happened and leave it at that.
            problem = "Live data stopped: " + e;
        } finally {
            closeFiles();
            finished = true;
        }
    }

    private void saveWaitingRows() {
        RowQueue.Row row;
        while ((row = queue.oldest()) != null) {
            recent.add(row);
            if (writer != null) saveRow(row);
            queue.done();
        }
    }

    private void saveRow(RowQueue.Row row) {
        try {
            line.setLength(0);
            addCsvLine(line, row);
            writer.append(line);
            shotLog.look(row);
        } catch (IOException | RuntimeException e) {
            stopSaving(e);
        }
    }

    /** Gives up on the files, such as when the hub is full. The live page keeps working. */
    private void stopSaving(Exception e) {
        String why = e instanceof IOException ? e.getMessage() : e.toString();
        if (problem.isEmpty()) problem = "Not saving the log: " + why;
        closeFiles();
    }

    static void addCsvHeader(StringBuilder text) {
        for (Columns.NumberColumn column : Columns.NUMBERS) {
            text.append(column.name).append(',');
        }
        for (int i = 0; i < Columns.WORDS.length; i++) {
            text.append(Columns.WORDS[i].name);
            text.append(i == Columns.WORDS.length - 1 ? '\n' : ',');
        }
    }

    static void addCsvLine(StringBuilder text, RowQueue.Row row) {
        for (int i = 0; i < row.numbers.length; i++) {
            TextTools.addNumber(text, row.numbers[i], Columns.NUMBERS[i].digits);
            text.append(',');
        }
        for (int i = 0; i < row.words.length; i++) {
            TextTools.addCsvWords(text, row.words[i]);
            text.append(i == row.words.length - 1 ? '\n' : ',');
        }
    }

    private void openFiles() throws IOException {
        if (!folder.isDirectory() && !folder.mkdirs()) {
            throw new IOException("can't make the folder " + folder);
        }
        File[] old = savedRuns(folder);
        deleteOldest(old);
        int number = old.length == 0 ? 1 : runNumber(old[old.length - 1]) + 1;
        String date = new SimpleDateFormat("yyyy-MM-dd_HH-mm-ss", Locale.US).format(new Date());
        String safeName = programName.replaceAll("[^A-Za-z0-9]+", "-");
        String name = String.format(Locale.US, "%04d_%s_%s", number, date, safeName);

        File csv = new File(folder, name + ".csv");
        file = new FileOutputStream(csv);
        writer = new BufferedWriter(new OutputStreamWriter(file, StandardCharsets.UTF_8), 1 << 15);
        shotLog = new ShotLog(new File(folder, name + "_robot_shots.csv"));
        line.setLength(0);
        addCsvHeader(line);
        writer.append(line);
        writer.flush();
        fileName = csv.getName();
    }

    private void flush() {
        try {
            if (writer != null) writer.flush();
        } catch (IOException e) {
            stopSaving(e);
        }
    }

    private void sync() {
        try {
            if (writer != null) {
                writer.flush();
                file.getFD().sync();
            }
        } catch (IOException e) {
            stopSaving(e);
        }
    }

    private void closeFiles() {
        BufferedWriter closing = writer;
        writer = null;
        if (closing != null) {
            try {
                closing.flush();
                file.getFD().sync();
            } catch (IOException e) {
                if (problem.isEmpty()) problem = "Couldn't finish the log: " + e.getMessage();
            }
            try {
                closing.close();
            } catch (IOException e) {
                // It is closed either way, and flush() above already said what went wrong.
            }
        }
        if (shotLog != null) shotLog.close();
    }

    /** Our saved files, oldest first. */
    static File[] savedRuns(File folder) {
        File[] files = folder.listFiles((dir, name) -> OURS.matcher(name).matches());
        if (files == null) return new File[0];
        Arrays.sort(files, (a, b) -> {
            int byNumber = Integer.compare(runNumber(a), runNumber(b));
            return byNumber != 0 ? byNumber : a.getName().compareTo(b.getName());
        });
        return files;
    }

    static int runNumber(File file) {
        String name = file.getName();
        try {
            return Integer.parseInt(name.substring(0, name.indexOf('_')));
        } catch (RuntimeException e) {
            return 0;
        }
    }

    private static void deleteOldest(File[] oldestFirst) {
        long total = 0;
        for (File f : oldestFirst) total += f.length();
        for (int i = 0; i < oldestFirst.length - 1; i++) {
            if (total <= KEEP_BYTES && !isNearlyFull(oldestFirst[i].getParentFile())) return;
            long size = oldestFirst[i].length();
            if (oldestFirst[i].delete()) total -= size;
        }
    }

    private static boolean isNearlyFull(File folder) {
        return folder.getTotalSpace() > 0 && folder.getUsableSpace() < KEEP_FREE;
    }
}
