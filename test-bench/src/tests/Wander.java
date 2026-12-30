package tests;
import org.firstinspires.ftc.teamcode.Settings;
import java.lang.reflect.*;
import java.nio.file.*;
import java.util.*;

/** How much does the wheel wander by itself at every speed? For a log without balls: "./java.sh tests.Wander <log.csv>". */
public final class Wander {
    public static void main(String[] a) throws Exception {
        for (String name : a) {
            List<String> lines = Files.readAllLines(Paths.get(name)); List<String> head = Arrays.asList(lines.get(0).split(",", -1));
            int T = head.indexOf("t_s"), G = head.indexOf("rpm_target"), R = head.indexOf("rpm_raw"), P = head.indexOf("shooter_power"), B = head.indexOf("battery_v");
            Class<?> w = Class.forName("org.firstinspires.ftc.teamcode.robot.WheelSpeed"), k = Class.forName("org.firstinspires.ftc.teamcode.checks.BallFeeler");
            Object wheel = DipsReal.make(w), feeler = DipsReal.make(k); Method wu = DipsReal.open(w, "update"), lost = DipsReal.open(w, "getLostRpm"), up = DipsReal.open(k, "update"); Field missing = k.getDeclaredField("missing"); missing.setAccessible(true); Field feltAt = k.getDeclaredField("feltAt"); feltAt.setAccessible(true);
            double before = Double.NaN, volts = 0, ready = 0, last = 0; Map<Integer, List<double[]>> all = new TreeMap<>();
            for (String s : lines.subList(1, lines.size())) {
                String[] q = s.split(",", -1); double t = Double.parseDouble(q[T]), rpm = Double.parseDouble(q[R]), goal = Double.parseDouble(q[G]), b = Double.parseDouble(q[B]), dt = Double.isNaN(before) ? 0.015 : t - before; before = t;
                wu.invoke(wheel, rpm, volts, dt, Settings.Shooter.KS, Settings.Shooter.KV, Settings.Shooter.KA, Settings.Shooter.COAST, Settings.Shooter.SMOOTH);
                volts = Double.parseDouble(q[P]) * b; if (goal != last) ready = 0; last = goal; ready = goal > 500 && (ready > 0 || Math.abs(rpm - goal) < 100) ? ready + dt : 0;
                boolean felt = (boolean) up.invoke(feeler, t, (double) lost.invoke(wheel), goal - rpm, ready > 0.4); double m = (double) missing.get(feeler); if (felt) feltAt.set(feeler, Double.NaN);
                if (ready > 1.4) all.computeIfAbsent((int) Math.round(goal / 100) * 100, z -> new ArrayList<>()).add(new double[]{m, goal - rpm, t});
            }
            System.out.println(Paths.get(name).getFileName());
            for (Map.Entry<Integer, List<double[]>> e : all.entrySet()) { double[] m = e.getValue().stream().mapToDouble(z -> z[0]).sorted().toArray(), r = e.getValue().stream().mapToDouble(z -> z[1]).sorted().toArray();
                System.out.printf("  %d RPM: %d loops, missing usually under %.0f, 1%% over %.0f, most %.0f; too slow: 1%% over %.0f, most %.0f%n", e.getKey(), m.length, m[m.length * 9 / 10], m[m.length * 99 / 100], m[m.length - 1], r[r.length * 99 / 100], r[r.length - 1]); }
        }
    }
}
