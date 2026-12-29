package org.firstinspires.ftc.teamcode.telemetry;

import org.firstinspires.ftc.teamcode.Settings;

import java.io.File;
import java.io.IOException;
import java.io.RandomAccessFile;
import java.nio.charset.StandardCharsets;
import java.util.Map;

/**
 * Answers the laptop when it asks for something. Each address gives back one thing:
 *
 *   /live           the page with the charts
 *   /live/about     column names and what program is running
 *   /live/now       the newest number for every column
 *   /live/rows      every row since the last time you asked, for charts     ?after=1234
 *   /live/loop      how long each part of the loop takes
 *   /live/logs      the list of saved files
 *   /live/log       part of one saved file        ?name=0042_...csv&from=0
 *   /live/settings  every number and switch in Settings.java
 *   /live/programs  the names of all the programs
 *
 * These do something, so they only answer to POST, which means a page can't do it by accident:
 *   /live/set       changes one setting           ?group=Shooter&name=KP&value=0.03
 *   /live/run       starts a program              ?program=TeleOp&seconds=20
 *                   (it waits for the first /live/keep, so a start that comes too late does nothing)
 *   /live/keep      "the laptop is still here", 4 times a second while that program is on
 *   /live/stop      stops whatever is running
 *
 * The laptop tool only calls /live/run after a person at the robot holds down a button.
 * RunGuard has the rest of the safety rules.
 * There is no robot code (Android) in this file, so it can be tested on a laptop.
 */
final class LivePages {
    /** The most of a file to send in one answer. The laptop just asks again for the next part. */
    private static final int MOST_BYTES = 512 * 1024;
    private static final int MOST_ROWS = 1000;

    private final File folder;
    private final LiveSettings settings = new LiveSettings();

    LivePages(File folder) {
        this.folder = folder;
    }

    /** What we send back. */
    static final class Answer {
        final int status;
        final String type;
        final byte[] body;

        Answer(int status, String type, byte[] body) {
            this.status = status;
            this.type = type;
            this.body = body;
        }

        static Answer json(StringBuilder text) {
            return new Answer(200, "application/json",
                    text.toString().getBytes(StandardCharsets.UTF_8));
        }

        static Answer sorry(int status, String why) {
            return new Answer(status, "text/plain", why.getBytes(StandardCharsets.UTF_8));
        }
    }

    Answer answer(String address, Map<String, String> questions, boolean post) {
        // STOP is never refused, even if somebody turned live view off while a program is on.
        // (At an event the robot never adds any of these pages, so there it doesn't matter.)
        boolean stop = post && address.equals("/live/stop");
        if (!stop && !Settings.isLiveViewAllowed()) {
            return Answer.sorry(403, "Live view is off, which is the rule at an event (R704). "
                    + "For practice, set COMPETITION = false and LIVE_VIEW = true in Settings.java.");
        }
        try {
            if (post) return doIt(address, questions);
            switch (address) {
                case "/live/about":
                    return about();
                case "/live/now":
                    return now();
                case "/live/rows":
                    return rows(numberFrom(questions.get("after"), 0));
                case "/live/loop":
                    return loop();
                case "/live/logs":
                    return logs();
                case "/live/log":
                    return log(questions.get("name"), numberFrom(questions.get("from"), 0));
                case "/live/settings":
                    return Answer.json(settings.list());
                case "/live/programs":
                    return programs();
                case "/live/set":
                case "/live/run":
                case "/live/keep":
                case "/live/stop":
                    return Answer.sorry(405, address + " has to be a POST.");
                default:
                    return Answer.sorry(404, "No such page: " + address);
            }
        } catch (IllegalArgumentException | IllegalStateException e) {
            return Answer.sorry(409, e.getMessage());
        } catch (IOException | RuntimeException e) {
            return Answer.sorry(500, "That didn't work: " + e);
        }
    }

    /** The four that change something. */
    private Answer doIt(String address, Map<String, String> questions) {
        if (address.equals("/live/set")) {
            return Answer.json(settings.set(
                    questions.get("group"), questions.get("name"), questions.get("value")));
        }
        RunGuard guard = RunGuard.current;
        if (guard == null) return Answer.sorry(503, "The robot app is still starting up.");
        double now = System.nanoTime() / 1e9;
        switch (address) {
            case "/live/run":
                guard.start(questions.get("program"), numberFrom(questions.get("seconds"), 0), now);
                break;
            case "/live/keep":
                guard.stillHere(now);
                break;
            case "/live/stop":
                guard.stop(now);
                break;
            default:
                return Answer.sorry(405, address + " only reads. Use GET.");
        }
        StringBuilder text = new StringBuilder(512);
        text.append('{');
        addStatus(text, LiveData.newest);
        return Answer.json(text.append('}'));
    }

    private Answer programs() {
        RunGuard guard = RunGuard.current;
        if (guard == null) return Answer.sorry(503, "The robot app is still starting up.");
        StringBuilder text = new StringBuilder(1024);
        text.append("{\"programs\":[");
        String comma = "";
        for (String name : guard.programs()) {
            text.append(comma);
            TextTools.addJsonWords(text, name);
            comma = ",";
        }
        return Answer.json(text.append("]}"));
    }

    private Answer about() {
        StringBuilder text = new StringBuilder(2048);
        text.append("{\"columns\":[");
        for (int i = 0; i < Columns.NUMBERS.length; i++) {
            if (i > 0) text.append(',');
            TextTools.addJsonWords(text, Columns.NUMBERS[i].name);
        }
        text.append("],\"words\":[");
        for (int i = 0; i < Columns.WORDS.length; i++) {
            if (i > 0) text.append(',');
            TextTools.addJsonWords(text, Columns.WORDS[i].name);
        }
        text.append("],");
        addStatus(text, LiveData.newest);
        text.append('}');
        return Answer.json(text);
    }

    private Answer now() {
        LiveData run = LiveData.newest;
        StringBuilder text = new StringBuilder(2048);
        text.append('{');
        addStatus(text, run);
        double[] numbers = run == null ? null : run.recent.newestNumbers();
        if (numbers != null) {
            String[] words = run.recent.newestWords();
            text.append(",\"values\":{");
            for (int i = 0; i < numbers.length; i++) {
                TextTools.addJsonWords(text, Columns.NUMBERS[i].name);
                text.append(':');
                TextTools.addJsonNumber(text, numbers[i], Columns.NUMBERS[i].digits);
                text.append(',');
            }
            for (int i = 0; i < words.length; i++) {
                TextTools.addJsonWords(text, Columns.WORDS[i].name);
                text.append(':');
                TextTools.addJsonWords(text, words[i]);
                text.append(i == words.length - 1 ? '}' : ',');
            }
        }
        text.append('}');
        return Answer.json(text);
    }

    private static void addStatus(StringBuilder text, LiveData run) {
        boolean running = run != null && run.isOn() && run.recent.secondsSinceLast() < 1;
        // The robot's clock and the laptop's clock don't agree, so we send ours along.
        text.append("\"clock_ms\":").append(System.currentTimeMillis());
        text.append(",\"running\":").append(running);
        text.append(",\"program\":");
        TextTools.addJsonWords(text, run == null ? "" : run.programName());
        text.append(",\"file\":");
        TextTools.addJsonWords(text, run == null ? "" : run.fileName());
        text.append(",\"problem\":");
        TextTools.addJsonWords(text, run == null ? "" : run.problem());
        text.append(",\"rows\":").append(run == null ? 0 : run.recent.count());

        RunGuard guard = RunGuard.current;
        if (guard == null) return;
        // What the robot app says is on, even for programs that don't use LiveData
        text.append(",\"active\":");
        TextTools.addJsonWords(text, guard.activeProgram());
        text.append(",\"started\":").append(guard.isStarted());
        text.append(",\"driver_station\":").append(guard.isDriverStationConnected());
        text.append(",\"laptop_run\":");
        TextTools.addJsonWords(text, guard.state());
        text.append(",\"laptop_run_left_s\":");
        TextTools.addJsonNumber(text, guard.secondsLeft(System.nanoTime() / 1e9), 1);
        text.append(",\"laptop_run_result\":");
        TextTools.addJsonWords(text, guard.result());
    }

    private Answer rows(long after) {
        LiveData run = LiveData.newest;
        StringBuilder text = new StringBuilder(1 << 16);
        text.append('{');
        if (run == null) {
            addStatus(text, null);
            text.append(",\"data\":[");
        } else {
            double[][] rows;
            // Nobody can add a row while we hold this. Otherwise "rows" could say 100 while we
            // send 102, and then the page would ask for the last 2 again and draw them twice.
            synchronized (run.recent) {
                addStatus(text, run);
                // A new run starts counting from zero, so "after" can be too big. Start over.
                long from = after > run.recent.count() ? 0 : after;
                rows = run.recent.after(from, MOST_ROWS);
            }
            text.append(",\"data\":[");
            for (int r = 0; r < rows.length; r++) {
                if (r > 0) text.append(',');
                text.append('[');
                for (int i = 0; i < rows[r].length; i++) {
                    if (i > 0) text.append(',');
                    TextTools.addJsonNumber(text, rows[r][i], Columns.NUMBERS[i].digits);
                }
                text.append(']');
            }
        }
        text.append("]}");
        return Answer.json(text);
    }

    private Answer loop() {
        LiveData run = LiveData.newest;
        StringBuilder text = new StringBuilder(1024);
        text.append("{\"parts\":[");
        if (run != null) {
            LoopTimer timer = run.timer;
            for (int i = 0; i < timer.parts(); i++) {
                if (i > 0) text.append(',');
                text.append("{\"name\":");
                TextTools.addJsonWords(text, timer.name(i));
                text.append(",\"average_ms\":");
                TextTools.addJsonNumber(text, timer.averageMs(i), 3);
                text.append(",\"usual_ms\":");
                TextTools.addJsonNumber(text, timer.slowerThan(i, 0.5), 2);
                text.append(",\"slow_1_in_100_ms\":");
                TextTools.addJsonNumber(text, timer.slowerThan(i, 0.99), 2);
                text.append(",\"worst_ms\":");
                TextTools.addJsonNumber(text, timer.worstMs(i), 2);
                text.append('}');
            }
        }
        text.append("]}");
        return Answer.json(text);
    }

    private Answer logs() {
        StringBuilder text = new StringBuilder(4096);
        text.append("{\"files\":[");
        File[] files = Recorder.savedRuns(folder);
        for (int i = files.length - 1; i >= 0; i--) { // newest first
            text.append("{\"name\":");
            TextTools.addJsonWords(text, files[i].getName());
            text.append(",\"bytes\":").append(files[i].length());
            text.append(",\"changed_ms\":").append(files[i].lastModified());
            text.append(i == 0 ? "}" : "},");
        }
        text.append("]}");
        return Answer.json(text);
    }

    private Answer log(String name, long from) throws IOException {
        // Only files from our own list, so nobody can ask for anything else on the hub.
        for (File file : Recorder.savedRuns(folder)) {
            if (!file.getName().equals(name)) continue;
            try (RandomAccessFile reader = new RandomAccessFile(file, "r")) {
                long left = Math.max(0, reader.length() - Math.max(0, from));
                byte[] bytes = new byte[(int) Math.min(left, MOST_BYTES)];
                reader.seek(Math.max(0, from));
                reader.readFully(bytes);
                return new Answer(200, "text/csv", bytes);
            }
        }
        return Answer.sorry(404, "No saved file called " + name);
    }

    private static long numberFrom(String text, long otherwise) {
        try {
            return text == null ? otherwise : Long.parseLong(text);
        } catch (NumberFormatException e) {
            return otherwise;
        }
    }
}
