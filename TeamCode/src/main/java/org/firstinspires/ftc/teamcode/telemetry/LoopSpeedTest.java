package org.firstinspires.ftc.teamcode.telemetry;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.shared.Snapshot;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

/**
 * Measures how long each kind of hardware talk takes, so we know what slows our loop down
 * instead of guessing. It finds the hubs, motors and Pinpoint by itself. Nothing to set up.
 *
 * HOW TO USE IT: press INIT, press PLAY, wait about 20 seconds, read the table. The slowest thing
 * is at the top. It is also saved next to the other runs, in a file ending in _loopspeed.csv.
 *
 * NOTHING SHOULD MOVE. The motors only ever get power 0 and power 0.0002. The hub turns 0.0002
 * into 6 out of 32767, which can't turn anything. We need the second number because the SDK skips
 * a power that is the same as the last one (it sends it again after half a second), and we want
 * to time the ones that really get sent. Servos are left alone, because the first command to a
 * servo makes it jump. A servo command is the same kind of message as a motor power.
 */
@TeleOp(name = "Test: loop speed", group = "2 Tests")
public class LoopSpeedTest extends LinearOpMode {
    private static final int TIMES = 150;
    private static final int LOOP_TIMES = 100;
    private static final double TINY_POWER = 0.0002;

    private List<LynxModule> hubs;
    private List<DcMotorEx> motors;
    private List<VoltageSensor> batteries;
    private List<GoBildaPinpointDriver> pinpoints;

    private final List<Result> results = new ArrayList<>();
    private Result slowestThing;
    private Result slowLoop;
    private Result fastLoop;

    private boolean tinyNext = false;
    private long voltageReadAt = 0;
    private String text = "";

    @Override
    public void runOpMode() {
        hubs = hardwareMap.getAll(LynxModule.class);
        motors = hardwareMap.getAll(DcMotorEx.class);
        batteries = hardwareMap.getAll(VoltageSensor.class);
        pinpoints = hardwareMap.getAll(GoBildaPinpointDriver.class);
        telemetry.addLine("Nothing should move. Press PLAY, then wait about 20 seconds.");
        telemetry.addLine("Found " + hubs.size() + " hubs, " + motors.size() + " motors, "
                + pinpoints.size() + " Pinpoint.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        List<LynxModule.BulkCachingMode> cachingBefore = new ArrayList<>();
        for (LynxModule hub : hubs) cachingBefore.add(hub.getBulkCachingMode());
        List<DcMotor.RunMode> modesBefore = new ArrayList<>();
        for (DcMotorEx motor : motors) modesBefore.add(motor.getMode());

        LiveData live = new LiveData();
        live.start(folder(), "Test: loop speed");
        try {
            for (DcMotorEx motor : motors) {
                motor.setPower(0);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            measureEachThing(live);
            measureTwoHubs();
            measureWholeLoops();
        } finally {
            live.stop();
            putBack(cachingBefore, modesBefore);
        }
        if (isStopRequested()) return; // stopped early, so there is no full table to show

        slowestFirst();
        String saved = save(live.fileName());
        while (opModeIsActive()) {
            showTable(saved);
            sleep(500);
        }
    }

    private void measureEachThing(LiveData live) {
        setCaching(LynxModule.BulkCachingMode.OFF);
        for (LynxModule hub : hubs) {
            measure("Bulk read, " + nameOf(hub), TIMES, hub::getBulkData);
            measure("Clear the bulk cache, " + nameOf(hub), TIMES, hub::clearBulkCache);
        }
        if (!motors.isEmpty()) {
            DcMotorEx motor = motors.get(0);
            measure("One encoder, no bulk read", TIMES, motor::getCurrentPosition);
            measure("Motor current", TIMES, () -> motor.getCurrent(CurrentUnit.AMPS));
            // The worst one here is about 3 times the usual one. That is normal: twice a second
            // the SDK also asks the hub for the motor's mode and turns the motor on again.
            measure("Motor power, sent", TIMES, () -> motor.setPower(nextPower()));
            motor.setPower(0);
            measure("Motor power, same as before (skipped)", TIMES, () -> motor.setPower(0));
        }
        if (!batteries.isEmpty()) {
            measure("Battery voltage", TIMES, batteries.get(0)::getVoltage);
        }
        if (!pinpoints.isEmpty()) {
            GoBildaPinpointDriver pinpoint = pinpoints.get(0);
            measure("Pinpoint, everything", TIMES, pinpoint::update);
            measure("Pinpoint, heading only", TIMES, () ->
                    pinpoint.update(GoBildaPinpointDriver.ReadData.ONLY_UPDATE_HEADING));
        }
        measureTelemetry();
        Snapshot snapshot = new Snapshot();
        measure("Live data update", TIMES, () -> {
            snapshot.time += 0.01;
            live.update(snapshot);
        });
        measure("String.format, one line", TIMES, () -> text = String.format(Locale.US,
                "x %.1f  y %.1f  heading %.0f  rpm %.0f", 12.34, -56.78, 90.1, 3000.2));
        slowestFirst();
        if (!results.isEmpty()) slowestThing = results.get(0);
    }

    /** update() only sends about 4 times a second. The rest of the time it returns right away. */
    private void measureTelemetry() {
        int normal = telemetry.getMsTransmissionInterval();
        telemetry.setAutoClear(false);
        telemetry.clearAll();
        telemetry.addLine("Nothing should move. Measuring the Driver Station messages.");
        for (int i = 1; i < 10; i++) telemetry.addData("Line " + i, "%.2f", i * 1.11);
        telemetry.setMsTransmissionInterval(0);
        measure("telemetry.update(), sent", LOOP_TIMES, telemetry::update);
        telemetry.setMsTransmissionInterval(60_000);
        measure("telemetry.update(), too soon to send", TIMES, telemetry::update);
        telemetry.setMsTransmissionInterval(normal);
        telemetry.setAutoClear(true);
    }

    /** Is it quicker to talk to two hubs at the same time, from two threads? */
    private void measureTwoHubs() {
        if (motors.isEmpty()) return;
        DcMotorEx first = motors.get(0);
        for (DcMotorEx second : motors) {
            if (second.getController() == first.getController()) continue;
            measure("Two hubs, one after the other", TIMES, () -> {
                double power = nextPower();
                first.setPower(power);
                second.setPower(power);
            });
            ExecutorService helper = Executors.newSingleThreadExecutor();
            measure("Two hubs, at the same time", TIMES, () -> {
                double power = nextPower();
                Future<?> other = helper.submit(() -> second.setPower(power));
                first.setPower(power);
                while (!other.isDone()) Thread.yield();
            });
            helper.shutdown();
            return;
        }
    }

    private void measureWholeLoops() {
        if (motors.isEmpty() || hubs.isEmpty()) return;
        setCaching(LynxModule.BulkCachingMode.OFF);
        slowLoop = measure("WHOLE LOOP, the slow way", LOOP_TIMES, this::slowLoop);
        setCaching(LynxModule.BulkCachingMode.MANUAL);
        fastLoop = measure("WHOLE LOOP, the fast way", LOOP_TIMES, this::fastLoop);
    }

    /** Asks for everything one piece at a time, every loop. */
    private void slowLoop() {
        double power = nextPower();
        for (DcMotorEx motor : motors) {
            motor.getCurrentPosition();
            motor.getVelocity();
            motor.getCurrent(CurrentUnit.AMPS);
            motor.setPower(power);
        }
        if (!batteries.isEmpty()) batteries.get(0).getVoltage();
        if (!pinpoints.isEmpty()) pinpoints.get(0).update();
    }

    /** The same robot, but each hub gets asked once, and only what changed gets sent. */
    private void fastLoop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        for (DcMotorEx motor : motors) {
            motor.getCurrentPosition(); // the first one on each hub reads everything on that hub
            motor.getVelocity();
        }
        // We pretend half of the motors need a new power. That is about right for a real loop.
        double power = nextPower();
        for (int i = 0; i < (motors.size() + 1) / 2; i++) motors.get(i).setPower(power);
        if (!batteries.isEmpty() && System.nanoTime() - voltageReadAt > 500_000_000L) {
            voltageReadAt = System.nanoTime();
            batteries.get(0).getVoltage();
        }
        if (!pinpoints.isEmpty()) pinpoints.get(0).update();
    }

    /** Does the work many times. Gives back the middle time and the worst one, or null if STOP. */
    private Result measure(String what, int times, Runnable work) {
        if (isStopRequested()) return null;
        if (!what.startsWith("telemetry")) { // that one has its own words on the screen
            telemetry.addLine("Nothing should move. Measuring: " + what);
            telemetry.update();
        }
        for (int i = 0; i < 3; i++) work.run(); // the first few are always slow, so don't count them
        double[] ms = new double[times];
        for (int i = 0; i < times; i++) {
            if (isStopRequested()) return null;
            long start = System.nanoTime();
            work.run();
            ms[i] = (System.nanoTime() - start) / 1e6;
        }
        Arrays.sort(ms);
        Result result = new Result(what, ms[times / 2], ms[times - 1], times);
        results.add(result);
        return result;
    }

    private static final class Result {
        final String what;
        final double usual;
        final double worst;
        final int times;

        Result(String what, double usual, double worst, int times) {
            this.what = what;
            this.usual = usual;
            this.worst = worst;
            this.times = times;
        }
    }

    private void slowestFirst() {
        Collections.sort(results, (a, b) -> Double.compare(b.usual, a.usual));
    }

    /** Goes back and forth, so the power is never the same twice in a row and always gets sent. */
    private double nextPower() {
        tinyNext = !tinyNext;
        return tinyNext ? TINY_POWER : 0;
    }

    private void setCaching(LynxModule.BulkCachingMode mode) {
        for (LynxModule hub : hubs) hub.setBulkCachingMode(mode);
    }

    /** Leaves the motors and hubs the way we found them, even after STOP or an error. */
    private void putBack(List<LynxModule.BulkCachingMode> caching, List<DcMotor.RunMode> modes) {
        // STOP interrupts this thread, and an interrupted thread can't talk to the hubs. So clear
        // that, put things back (well under a tenth of a second), and then set it again.
        boolean stopping = Thread.interrupted();
        for (DcMotorEx motor : motors) {
            // If STOP cut off a write, the SDK thinks it was sent and would skip the same number.
            // Two different numbers in a row make sure the 0 really gets there.
            motor.setPower(TINY_POWER);
            motor.setPower(0);
        }
        for (int i = 0; i < modes.size(); i++) {
            // This keeps the zero power behavior too. We never change that.
            if (modes.get(i) != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                motors.get(i).setMode(modes.get(i));
            }
        }
        for (int i = 0; i < caching.size(); i++) hubs.get(i).setBulkCachingMode(caching.get(i));
        if (stopping) Thread.currentThread().interrupt();
    }

    private String verdict() {
        if (slowLoop == null || fastLoop == null) return "No motors found, so no whole loop to time.";
        return String.format(Locale.US, "The slow way takes %.0f ms a loop, the fast way %.0f ms. "
                        + "The slowest single thing is \"%s\" at %.1f ms.",
                slowLoop.usual, fastLoop.usual, slowestThing.what, slowestThing.usual);
    }

    private void showTable(String saved) {
        telemetry.addLine(verdict());
        telemetry.addLine("Usual ms (worst ms)");
        for (Result r : results) {
            telemetry.addLine(String.format(Locale.US, "%.2f (%.1f)  %s", r.usual, r.worst, r.what));
        }
        telemetry.addLine(saved);
        telemetry.update();
    }

    /** Saves the table next to this run's other file, with the same number and date in the name. */
    private String save(String runName) {
        if (runName.isEmpty()) return "Not saved. Log files are off, or the folder can't be used.";
        String name = runName.replace(".csv", "_loopspeed.csv");
        try (FileOutputStream out = new FileOutputStream(new File(folder(), name));
             OutputStreamWriter file = new OutputStreamWriter(out, StandardCharsets.UTF_8)) {
            file.write("what,usual_ms,worst_ms,times\n");
            for (Result r : results) {
                file.write(String.format(Locale.US, "\"%s\",%.4f,%.4f,%d\n",
                        r.what, r.usual, r.worst, r.times));
            }
            file.flush();
            out.getFD().sync(); // so it survives somebody switching the robot off
            return "Saved as " + name;
        } catch (IOException e) {
            return "Not saved: " + e.getMessage();
        }
    }

    /** Where to save. The test on the laptop uses a different folder. */
    File folder() {
        return new File(AppUtil.FIRST_FOLDER, "livedata");
    }

    private String nameOf(LynxModule hub) {
        for (String name : hardwareMap.getNamesOf(hub)) return name;
        return "hub " + hub.getModuleAddress();
    }
}
