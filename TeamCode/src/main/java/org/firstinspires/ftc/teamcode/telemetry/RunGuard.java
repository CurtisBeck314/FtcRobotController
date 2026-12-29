package org.firstinspires.ftc.teamcode.telemetry;

import java.util.List;

/**
 * Keeps us safe when a program is started from the laptop instead of the Driver Station.
 *
 * The laptop only asks for a start after a person at the robot holds down a button. Then this
 * class watches the whole time, on the robot, and presses STOP by itself if
 *   - the time limit is up,
 *   - the laptop goes quiet (Wi-Fi drops, cable falls out, lid closes), or
 *   - the Driver Station isn't connected, because then nobody could press stop.
 *
 * It lets go as soon as a person presses INIT on the Driver Station. Two things can still stop a
 * person's program: STOP on the laptop, because that stops anything, and pressing INIT in the very
 * moment that our own program is starting or stopping. Then just press INIT again.
 *
 * There is no robot code (Android) in this file, so it can be tested on a laptop.
 */
final class RunGuard {
    static final double MOST_SECONDS = 180;
    /** Time for the program to get ready between INIT and START. */
    private static final double INIT_SECONDS = 1.5;
    /** Longest we go without hearing from the laptop. It checks in about 4 times a second. */
    private static final double QUIET_SECONDS = 1.5;
    /** START needs the laptop to have checked in this recently, so nothing moves without it. */
    private static final double JUST_HEARD_SECONDS = 0.5;
    /** How long after STOP on the laptop we say no to a start. */
    private static final double AFTER_STOP_SECONDS = 3;
    /** Longest we wait for the robot to do what we asked. */
    private static final double SLOW_SECONDS = 6;

    /** The few things we need from the robot app. RemoteStart does them for real. */
    interface RobotApp {
        List<String> programs();
        /** The program that is in INIT or running now, or "" if there isn't one. */
        String activeProgram();
        boolean isStarted();
        boolean isDriverStationConnected();
        /** True once a person pressed INIT after us, even for the same program. */
        boolean isTakenOver();
        void init(String program);
        void start();
        void stop();
    }

    /** The one watching now. Null until the robot app is ready, or if it began with live view off. */
    static volatile RunGuard current = null;

    private enum Step { NOTHING, GETTING_READY, RUNNING }

    private final RobotApp robot;
    private Step step = Step.NOTHING;
    private String program = "";
    private double seconds;
    private double stepBegan;
    private double lastHeard;
    private double stopPressed = Double.NEGATIVE_INFINITY; // never
    private boolean askedInit;
    private boolean sawInit;
    private boolean askedStart;
    private String result = "";

    RunGuard(RobotApp robot) {
        this.robot = robot;
    }

    /** The laptop asks for a start. Says why in plain words if the answer is no. */
    synchronized void start(String name, double howLong, double now) {
        // On slow Wi-Fi, STOP can get here before the start it was meant to cancel.
        if (now - stopPressed < AFTER_STOP_SECONDS) {
            throw new IllegalStateException("STOP was just pressed. Wait 3 seconds and ask again.");
        }
        if (!robot.isDriverStationConnected()) {
            throw new IllegalStateException("Connect the Driver Station first, so someone can press stop.");
        }
        if (step != Step.NOTHING || !robot.activeProgram().isEmpty()) {
            throw new IllegalStateException("Another program is on: "
                    + (step != Step.NOTHING ? program : robot.activeProgram()) + ". Stop it first.");
        }
        if (!robot.programs().contains(name)) {
            throw new IllegalArgumentException("There is no program called " + name);
        }
        if (!(howLong >= 1 && howLong <= MOST_SECONDS)) {
            throw new IllegalArgumentException("The time limit has to be from 1 to "
                    + (int) MOST_SECONDS + " seconds.");
        }
        program = name;
        seconds = howLong;
        lastHeard = now;
        askedInit = false;
        sawInit = false;
        askedStart = false;
        result = "";
        go(Step.GETTING_READY, now); // check() presses INIT
    }

    /** The laptop checks in, so we know it's still there. */
    synchronized void stillHere(double now) {
        lastHeard = now;
    }

    /** STOP was pressed on the laptop. This stops anything, no matter who started it. */
    synchronized void stop(double now) {
        stopPressed = now;
        if (step != Step.NOTHING) finish("Stopped from the laptop.");
        else robot.stop();
    }

    /** Call this about 20 times a second. */
    synchronized void check(double now) {
        if (step == Step.NOTHING) return;
        String active = robot.activeProgram();
        if (active.equals(program) && !sawInit) {
            sawInit = true;
            stepBegan = now; // the wait before START counts from INIT, not from when they asked
        }
        double time = now - stepBegan;

        if (sawInit && active.equals(program) && robot.isTakenOver()) {
            result = "Somebody pressed INIT on the Driver Station.";
            step = Step.NOTHING;
        } else if (!active.equals(program) && (sawInit || !active.isEmpty())) {
            // It ended by itself, crashed, or a person picked something else on the Driver Station.
            // Theirs isn't ours to stop, so forget about it.
            result = active.isEmpty() ? "The program ended." : "Somebody started " + active + " instead.";
            step = Step.NOTHING;
        } else if (now - lastHeard > QUIET_SECONDS) {
            finish("Stopped because the laptop went quiet.");
        } else if (!robot.isDriverStationConnected()) {
            finish("Stopped because the Driver Station disconnected.");
        } else if (step == Step.GETTING_READY) {
            if (!askedInit) {
                // Wait until the laptop checks in. Bad Wi-Fi can bring a start so late that the laptop
                // already told people it failed. Then it never checks in, and nothing happens.
                if (lastHeard > stepBegan) {
                    askedInit = true;
                    robot.init(program);
                }
            } else if (!sawInit && time > SLOW_SECONDS) {
                finish("Stopped because the program never got to INIT.");
            } else if (robot.isStarted() && sawInit) {
                go(Step.RUNNING, now);
            } else if (sawInit && !askedStart && time > INIT_SECONDS
                    && now - lastHeard < JUST_HEARD_SECONDS) {
                askedStart = true;
                robot.start();
            } else if (askedStart && time > INIT_SECONDS + SLOW_SECONDS) {
                finish("Stopped because the program didn't start.");
            }
        } else if (time > seconds) {
            finish("Stopped because its " + (int) Math.round(seconds) + " seconds were up.");
        }
    }

    /** "", "getting ready" or "running". Only about programs started from the laptop. */
    synchronized String state() {
        return step == Step.NOTHING ? "" : step == Step.RUNNING ? "running" : "getting ready";
    }

    /** How the last one ended, in plain words. */
    synchronized String result() {
        return result;
    }

    /** What is on right now, no matter who started it. "" if nothing is. */
    String activeProgram() {
        return robot.activeProgram();
    }

    boolean isStarted() {
        return robot.isStarted() && !robot.activeProgram().isEmpty();
    }

    boolean isDriverStationConnected() {
        return robot.isDriverStationConnected();
    }

    List<String> programs() {
        return robot.programs();
    }

    synchronized double secondsLeft(double now) {
        return step == Step.RUNNING ? Math.max(0, seconds - (now - stepBegan)) : 0;
    }

    private void finish(String why) {
        result = why;
        step = Step.NOTHING;
        robot.stop();
    }

    private void go(Step next, double now) {
        step = next;
        stepBegan = now;
    }
}
