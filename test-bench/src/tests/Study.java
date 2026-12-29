package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.checks.ShooterStudy;
import org.firstinspires.ftc.teamcode.robot.*;
import java.util.*;
import static tests.Tele.*;

/**
 * Plays the whole "Shooter Study": finds the top speed, then the 16 rounds. "./java.sh tests.Study 3 1.2 55" is seed 3, a ball that takes
 * 1.2 joules at 3000 RPM, and RPM_PER_BALL = 55. Prints every round: how many came out for each feed, how many got counted, the real times between them.
 */
public final class Study {
    static void load(int balls) { p.onBoard = balls; for (int i = 0; i < 4; i++) { m.pad1.dpad_down = true; m.run(0.06, null); m.pad1.dpad_down = false; m.run(0.06, null); } for (int i = 0; i < balls; i++) { m.pad1.dpad_up = true; m.run(0.06, null); m.pad1.dpad_up = false; m.run(0.06, null); } }
    static void tapA() { m.pad1.a = true; m.run(0.1, null); m.pad1.a = false; m.run(0.1, null); }
    /** One A press, until it waits for the next one. */
    static String shoot() {
        int before = p.shots.size(), counted = r().balls.getShots(); double t0 = m.time(); tapA(); m.runUntil(60, () -> nap() && m.says("A (cross) = shoot") || m.says("ROUNDS DONE"));
        StringBuilder text = new StringBuilder(); double last = Double.NaN; double most = 0;
        for (int i = before; i < p.shots.size(); i++) { double[] s = p.shots.get(i); text.append(Double.isNaN(last) ? f("%5.0f RPM  ", s[1]) : f("+%.2f ", s[0] - last)); last = s[0]; most = Math.max(most, s[1]); fastest = Math.max(fastest, s[1]); }
        outs = p.shots.size() - before; counts = r().balls.getShots() - counted;
        return f("%d out, %d counted, %4.1f s   ", outs, counts, m.time() - t0) + text;
    }
    /** Saving the log is a real thread, so give it time to keep up. */
    static boolean saving; static boolean nap() { if (saving) try { Thread.sleep(1); } catch (InterruptedException e) { } return true; }
    static Robot r() { try { java.lang.reflect.Field x = ShooterStudy.class.getDeclaredField("robot"); x.setAccessible(true); return (Robot) x.get(m.op); } catch (Exception e) { throw new RuntimeException(e); } }
    static int outs, counts; static double fastest;

    public static void main(String[] a) throws Exception {
        long seed = a.length > 0 ? Long.parseLong(a[0]) : 1; Measured.file = java.io.File.createTempFile("measured", ".txt"); Measured.file.delete();
        shooterTuned(); MatchMemory.forget(); ShooterStudy.forget(); p = new PretendRobot(seed); if (a.length > 1) p.ballJoules = Double.parseDouble(a[1]); if (a.length > 2) Settings.Counting.RPM_PER_BALL = Double.parseDouble(a[2]);
        if (Boolean.getBoolean("real")) p.realWheel(); saving = a.length > 3; m = new Match(p); Settings.Switches.SAVE_LOG_FILES = saving; p.place(-12.75, -45, 90); m.init(new ShooterStudy(), 0.5, null); m.start(); m.run(0.3, null);
        load(4); for (int i = 0; i < 5; i++) { if (p.onBoard == 0) load(4); System.out.println("part 1: " + shoot()); }
        m.pad1.x = true; m.run(0.1, null); m.pad1.x = false; m.run(0.2, null); System.out.println(m.says("top speed is 3000") ? "TOP is 3000" : "TOP IS WRONG"); fastest = 0; int wrong = 0, notFour = 0; double t0 = m.time();
        for (int i = 1; i <= 16; i++) { load(4); String line = shoot(); if (outs != counts) wrong++; if (outs != 4) notFour++; System.out.println("round " + i + ": " + line); }
        System.out.println(f("SUM seed %d: %d rounds counted wrong, %d without four, fastest ball %.0f RPM, %.0f s, done %s", seed, wrong, notFour, fastest, m.time() - t0, m.says("ROUNDS DONE"))); m.stop(); if (a.length > 3) Thread.sleep(3000);
    }
}
