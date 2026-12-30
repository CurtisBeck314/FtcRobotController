package tests;
import org.firstinspires.ftc.teamcode.Settings;
import java.lang.reflect.*;
import java.nio.file.*;
import java.util.*;

/** Plays a real log from the robot through "One Ball"'s way of feeling a ball: "./java.sh tests.DipsTap <log.csv>". */
public final class DipsTap {
    public static void main(String[] a) throws Exception {
        List<String> lines = Files.readAllLines(Paths.get(a[0])); List<String> head = Arrays.asList(lines.get(0).split(",", -1));
        int T = head.indexOf("t_s"), G = head.indexOf("rpm_target"), R = head.indexOf("rpm_raw"), P = head.indexOf("shooter_power"), B = head.indexOf("battery_v"), X = head.indexOf("transfer_power"), I = head.indexOf("intake_power"), O = head.indexOf("trigger_open");
        Class<?> w = Class.forName("org.firstinspires.ftc.teamcode.robot.WheelSpeed"), k = Class.forName("org.firstinspires.ftc.teamcode.checks.BallFeeler");
        Object wheel = DipsReal.make(w), feeler = DipsReal.make(k); Method wu = DipsReal.open(w, "update"), lost = DipsReal.open(w, "getLostRpm"), up = DipsReal.open(k, "update"), feeling = DipsReal.open(k, "isFeeling"), most = DipsReal.open(k, "getMost"), missing = DipsReal.open(k, "getMissing");
        double before = Double.NaN, volts = 0, ready = 0, top = 0, topAt = 0, quiet = 0; boolean was = false; int loops = 0;
        for (String s : lines.subList(1, lines.size())) {
            String[] q = s.split(",", -1); double t = Double.parseDouble(q[T]), rpm = Double.parseDouble(q[R]), goal = Double.parseDouble(q[G]), b = Double.parseDouble(q[B]), dt = Double.isNaN(before) ? 0.015 : t - before; before = t;
            wu.invoke(wheel, rpm, volts, dt, Settings.Shooter.KS, Settings.Shooter.KV, Settings.Shooter.KA, Settings.Shooter.COAST, Settings.Shooter.SMOOTH);
            volts = Double.parseDouble(q[P]) * b; ready = goal > 500 && (ready > 0.4 || Math.abs(rpm - goal) < 150) ? ready + dt : 0; boolean watch = ready > 0.4; if (watch) loops++;
            boolean felt = (boolean) up.invoke(feeler, t, (double) lost.invoke(wheel), goal - rpm, watch), now = (boolean) feeling.invoke(feeler);
            if (felt) System.out.printf("felt at %.3f (raw " + rpm + "), target %.0f, intake %s, transfer %s, trigger %s", t, goal, q[I], q[X], q[O].equals("1") ? "open" : "closed");
            for (String z : System.getProperty("at", "").split(",")) if (!z.isEmpty() && t > Double.parseDouble(z) - 0.45 && t < Double.parseDouble(z) + 0.55) System.out.printf("%n  %.3f raw %.0f power %s volts %.2f lost %.0f missing %.0f tr %s", t, rpm, q[P], b, (double) lost.invoke(wheel), (double) missing.invoke(feeler), q[X]);
            if (was && !now) System.out.printf("   -> %.0f RPM lost%n", (double) most.invoke(feeler)); was = now;
            if (watch && !now && !felt) { double m = (double) missing.invoke(feeler); if (m > top) { top = m; topAt = t; } if (m > 70 && t > quiet) { System.out.printf("   nearly at %.3f: %.0f%n", t, m); quiet = t + 0.05; } }
        }
        System.out.printf("%s: %d loops, most missing without a ball %.0f at %.2f%n", Paths.get(a[0]).getFileName(), loops, top, topAt);
    }
}
