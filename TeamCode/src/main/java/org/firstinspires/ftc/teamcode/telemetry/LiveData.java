package org.firstinspires.ftc.teamcode.telemetry;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.shared.Snapshot;

import java.io.File;

/**
 * Saves everything the robot does, and shows it live on a laptop.
 *
 * WHAT YOU GET
 *   1. A file for every run, saved on the Control Hub. Each loop is one line. It opens in Excel.
 *   2. A live page with charts and the robot on the field: http://192.168.43.1:8080/live on the
 *      robot's Wi-Fi, or http://localhost:8080/live with the USB-C cable and the laptop tool.
 *   3. A page to change any number in Settings.java live: the same address with /tune at the end.
 *
 * HOW TO TURN IT OFF (Switches, in Settings.java)
 *   COMPETITION = true      the whole time we're at an event. Rule R704 doesn't allow live data
 *                           there. The files still get saved, which is allowed.
 *   LIVE_VIEW = false       turns off only the live pages.
 *   SAVE_LOG_FILES = false  turns off only the files.
 *
 * HOW THE ROBOT CODE USES IT
 *   live.start(hardwareMap, "TeleOp")   once, at the beginning
 *   live.update(snapshot)               once per loop
 *   live.stop()                         at the end
 *
 * Nothing in here can stop the robot. If something breaks, it gives up, and problem() says why.
 */
public final class LiveData {
    /** The newest run, so the web page can find it. It stays here after the run ends. */
    static volatile LiveData newest = null;

    volatile RecentRows recent = new RecentRows();
    final LoopTimer timer = new LoopTimer();
    private RowQueue queue = new RowQueue();
    private Recorder recorder;

    private String programName = "";
    private volatile boolean on = false;
    private volatile String problem = "";

    /** Call once, before the loop starts. The name goes in the file name. */
    public void start(HardwareMap hardwareMap, String programName) {
        start(new File(AppUtil.FIRST_FOLDER, "livedata"), programName);
    }

    /** Same as above, but you pick the folder. The pretend robot uses this one. */
    void start(File folder, String programName) {
        if (on) return; // already going, so one start is enough
        try {
            this.programName = programName == null ? "" : programName;
            if (newest != null) newest.stop(); // in case the last program crashed and never did
            boolean save = Settings.Switches.SAVE_LOG_FILES;
            on = save || Settings.isLiveViewAllowed();
            if (!on) return;
            if (recorder != null) { // used before: begin again with nothing in memory
                recent = new RecentRows();
                queue = new RowQueue();
            }
            recorder = new Recorder(queue, recent, folder, this.programName, save);
            recorder.begin();
            newest = this;
        } catch (RuntimeException e) {
            giveUp(e);
        }
    }

    /** Call once per loop, after the snapshot is filled in. Takes about 0.01 ms. */
    public void update(Snapshot now) {
        if (!on) return;
        try {
            queue.add(now);
        } catch (RuntimeException e) {
            giveUp(e);
        }
    }

    /** Call when the program ends. Returns right away. The files finish saving on their own. */
    public void stop() {
        on = false;
        if (recorder != null) recorder.finish();
    }

    /** Times each part of the loop. See LoopTimer. */
    public LoopTimer timer() {
        return timer;
    }

    /** What went wrong, in plain words, or "" if all is well. Good to show on the Driver Station. */
    public String problem() {
        if (!problem.isEmpty()) return problem;
        if (recorder != null && !recorder.problem().isEmpty()) return recorder.problem();
        if (queue.thrownAway() > 0) return "Log fell behind. Rows lost: " + queue.thrownAway();
        return "";
    }

    String programName() {
        return programName;
    }

    boolean isOn() {
        return on;
    }

    String fileName() {
        return recorder == null ? "" : recorder.fileName();
    }

    boolean isFinished() {
        return recorder == null || recorder.isFinished();
    }

    private void giveUp(RuntimeException e) {
        on = false;
        problem = "Live data turned itself off: " + e;
    }
}
