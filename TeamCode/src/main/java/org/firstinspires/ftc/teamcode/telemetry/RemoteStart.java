package org.firstinspires.ftc.teamcode.telemetry;

import android.content.Context;

import com.qualcomm.ftccommon.FtcEventLoop;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import org.firstinspires.ftc.robotcore.internal.network.NetworkConnectionHandler;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.firstinspires.ftc.robotcore.internal.opmode.RegisteredOpModes;
import org.firstinspires.ftc.teamcode.Settings;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Lets the laptop press INIT, START and STOP, the same way the Driver Station does.
 * RunGuard decides when that's allowed and when to stop. This file only pushes the buttons.
 *
 * The robot app calls attach() by itself when it starts, because of the @OnCreateEventLoop line.
 * If live view is off when the robot turns on (COMPETITION = true in Settings.java), it does
 * nothing at all.
 *
 * WHY IT KEEPS TRACK OF WHO PRESSED WHAT
 * The robot app doesn't say who pressed a button, and our START isn't tied to our program. If a
 * person presses INIT for another program in the same moment, the app gives our START to theirs.
 * So we remember what we asked for, and a person's INIT always wins. The methods that use this are
 * "synchronized", which means only one of them runs at a time.
 *
 * One gap is left. If a person presses INIT on the same program in the few milliseconds before our
 * INIT happens, we can't tell them apart and treat it as ours, time limit and all.
 */
public final class RemoteStart implements RunGuard.RobotApp, OpModeManagerNotifier.Notifications {
    /** The robot app only keeps a loose hold on listeners, so we have to hang on to this one. */
    private static RemoteStart me = null;

    private final OpModeManagerImpl manager;
    private volatile boolean started = false;
    /** We asked for an INIT, and it hasn't happened yet. */
    private boolean initAsked = false;
    /** We pressed START, and nothing has started yet. */
    private boolean startAsked = false;
    /** The last INIT wasn't ours, so a person pressed it on the Driver Station. */
    private volatile boolean takenOver = false;

    @OnCreateEventLoop
    public static void attach(Context context, FtcEventLoop app) {
        boolean first = me == null;
        // "Restart Robot" makes a new manager. Once we're hooked up, always move to the new one,
        // even with live view off, or STOP on the laptop would go to the old one.
        if (first && !Settings.isLiveViewAllowed()) return;
        me = new RemoteStart(app);
        RunGuard.current = new RunGuard(me);
        if (first) {
            Thread watcher = new Thread(RemoteStart::watch, "live-run-guard");
            watcher.setDaemon(true);
            watcher.start();
        }
    }

    RemoteStart(FtcEventLoop app) {
        this.manager = app.getOpModeManager();
        manager.registerListener(this);
    }

    private static void watch() {
        while (true) {
            try {
                RunGuard.current.check(System.nanoTime() / 1e9);
            } catch (RuntimeException ignored) {
                // Try again in a moment. This thread must never die.
            }
            try {
                Thread.sleep(50);
            } catch (InterruptedException ignored) {
                // Same here.
            }
        }
    }

    @Override
    public List<String> programs() {
        List<String> names = new ArrayList<>();
        for (OpModeMeta one : RegisteredOpModes.getInstance().getOpModes()) {
            if (one.flavor != OpModeMeta.Flavor.SYSTEM) names.add(one.name);
        }
        Collections.sort(names);
        return names;
    }

    @Override
    public String activeProgram() {
        String name = manager.getActiveOpModeName();
        return name == null || name.equals(OpModeManagerImpl.DEFAULT_OP_MODE_NAME) ? "" : name;
    }

    @Override
    public boolean isStarted() {
        return started;
    }

    @Override
    public boolean isDriverStationConnected() {
        return NetworkConnectionHandler.getInstance().isPeerConnected();
    }

    @Override
    public boolean isTakenOver() {
        return takenOver;
    }

    @Override
    public synchronized void init(String program) {
        takenOver = false;
        initAsked = true;
        manager.initOpMode(program, true); // true: only if nothing else is on
    }

    @Override
    public synchronized void start() {
        // A person may have pressed STOP or INIT a moment ago. Then there's nothing of ours to start.
        if (takenOver || activeProgram().isEmpty()) return;
        startAsked = true;
        manager.startActiveOpMode();
    }

    @Override
    public synchronized void stop() {
        // This is what the Driver Station's stop button does. It also cancels an INIT or START that
        // we asked for a moment ago and that hasn't happened yet.
        initAsked = false;
        startAsked = false;
        manager.initOpMode(OpModeManagerImpl.DEFAULT_OP_MODE_NAME);
    }

    // The robot app calls these three.

    @Override
    public synchronized void onOpModePreInit(OpMode opMode) {
        started = false;
        // An INIT here means a person pressed something just as we pressed START. The robot app
        // would give our START to their program, so stop before it moves. They can press INIT again.
        if (startAsked) stop();
        // This one means "nothing is on". It comes after the line above, because the person's
        // program can be next in line, with our START.
        if (opMode instanceof OpModeManagerImpl.DefaultOpMode) return;
        takenOver = !initAsked;
        initAsked = false;
    }

    @Override
    public synchronized void onOpModePreStart(OpMode opMode) {
        started = true;
        startAsked = false;
    }

    @Override
    public void onOpModePostStop(OpMode opMode) {
        started = false;
    }
}
