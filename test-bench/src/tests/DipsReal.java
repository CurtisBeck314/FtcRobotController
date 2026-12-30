package tests;
import org.firstinspires.ftc.teamcode.Settings;
import java.lang.reflect.*;
import java.nio.file.*;
import java.util.*;

/** Plays a real log from the robot through Feed Study's dip finder and the shot counter: "./java.sh tests.DipsReal <log.csv>". With no ball near the wheel, both should find nothing. */
public final class DipsReal {
    public static void main(String[] a) throws Exception {
        List<String> lines = Files.readAllLines(Paths.get(a[0])); List<String> head = Arrays.asList(lines.get(0).split(",", -1));
        int T = head.indexOf("t_s"), G = head.indexOf("rpm_target"), R = head.indexOf("rpm_raw"), P = head.indexOf("shooter_power"), B = head.indexOf("battery_v"), X = head.indexOf("transfer_power");
        Class<?> w = Class.forName("org.firstinspires.ftc.teamcode.robot.WheelSpeed"), d = Class.forName("org.firstinspires.ftc.teamcode.checks.DipFinder"), c = Class.forName("org.firstinspires.ftc.teamcode.robot.ShotCounter");
        Object wheel = make(w), dips = make(d), counter = make(c); Method wu = open(w, "update"), du = open(d, "update"), lost = open(w, "getLostRpm"), cu = open(c, "update"), miss = open(c, "getMissing");
        double before = Double.NaN, volts = 0, most = 0, ready = 0; int found = 0, counted = 0, loops = 0; double base = Double.parseDouble(System.getProperty("bite", "0"));
        for (String s : lines.subList(1, lines.size())) {
            String[] q = s.split(",", -1); double t = Double.parseDouble(q[T]), rpm = Double.parseDouble(q[R]), goal = Double.parseDouble(q[G]), b = Double.parseDouble(q[B]);
            double dt = Double.isNaN(before) ? 0.015 : t - before; before = t;
            wu.invoke(wheel, rpm, volts, dt, Settings.Shooter.KS, Settings.Shooter.KV, Settings.Shooter.KA, Settings.Shooter.COAST, Settings.Shooter.SMOOTH);
            volts = Double.parseDouble(q[P]) * b; ready = goal > 500 && Math.abs(rpm - goal) < 150 ? ready + dt : 0; boolean watch = ready > 0.4; if (watch) loops++;
            double l = (double) lost.invoke(wheel);
            if ((boolean) du.invoke(dips, t, dt, l, watch, true)) { found++; System.out.printf("dip at %.3f, target %.0f, rpm %.0f%n", t, goal, rpm); }
            if ((boolean) cu.invoke(counter, l, watch, dt, Math.max(35, Settings.Counting.RPM_PER_BALL * goal / Settings.Counting.AT_RPM))) { counted++; System.out.printf("counted at %.3f%n", t); }
            if (watch) most = Math.max(most, (double) miss.invoke(counter));
        }
        System.out.printf("%s: %d loops watched, %d dips, %d counted, most missing %.0f RPM%n", Paths.get(a[0]).getFileName(), loops, found, counted, most);
    }
    static Object make(Class<?> k) throws Exception { Constructor<?> x = k.getDeclaredConstructor(); x.setAccessible(true); return x.newInstance(); }
    static Method open(Class<?> k, String name) { for (Method x : k.getDeclaredMethods()) if (x.getName().equals(name)) { x.setAccessible(true); return x; } throw new RuntimeException(name); }
}
