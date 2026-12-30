package tests;
import org.firstinspires.ftc.teamcode.Settings;
import java.lang.reflect.*;
import java.nio.file.*;
import java.util.*;

/** Plays a real log through the shot counter TeleOp and Auto use, and prints when it counted: "./java.sh tests.DipsCount <log.csv>". -Dbite=115 tries another RPM_PER_BALL. */
public final class DipsCount {
    public static void main(String[] a) throws Exception {
        List<String> lines = Files.readAllLines(Paths.get(a[0])); List<String> head = Arrays.asList(lines.get(0).split(",", -1));
        int T = head.indexOf("t_s"), G = head.indexOf("rpm_target"), R = head.indexOf("rpm_raw"), P = head.indexOf("shooter_power"), B = head.indexOf("battery_v"), X = head.indexOf("transfer_power"), O = head.indexOf("trigger_open");
        Class<?> w = Class.forName("org.firstinspires.ftc.teamcode.robot.WheelSpeed"), k = Class.forName("org.firstinspires.ftc.teamcode.robot.ShotCounter");
        Object wheel = DipsReal.make(w), counter = DipsReal.make(k); Method wu = DipsReal.open(w, "update"), lost = DipsReal.open(w, "getLostRpm"), up = DipsReal.open(k, "update"), forgiven = DipsReal.open(k, "getForgiven"), missing = DipsReal.open(k, "getMissing");
        double bite = Double.parseDouble(System.getProperty("bite", "" + Settings.Counting.RPM_PER_BALL * 3000 / Settings.Counting.AT_RPM)), before = Double.NaN, volts = 0, trim = 0, fed = -9, last = -9; int all = 0;
        for (String s : lines.subList(1, lines.size())) {
            String[] q = s.split(",", -1); double t = Double.parseDouble(q[T]), rpm = Double.parseDouble(q[R]), goal = Double.parseDouble(q[G]), b = Double.parseDouble(q[B]), dt = Double.isNaN(before) ? 0.015 : t - before; before = t;
            wu.invoke(wheel, rpm, volts, dt, Settings.Shooter.KS + trim, Settings.Shooter.KV, Settings.Shooter.KA, Settings.Shooter.COAST, Settings.Shooter.SMOOTH);
            volts = Double.parseDouble(q[P]) * b; boolean open = q[O].equals("1"); if (open && Double.parseDouble(q[X]) != 0) fed = t; boolean can = goal > 500 && Math.abs(rpm - goal) < 600 && t - fed < 0.5;
            boolean shot = (boolean) up.invoke(counter, (double) lost.invoke(wheel), can, dt, bite);
            if (goal > 500 && Math.abs(rpm - goal) < 300 && volts > 1) trim = Math.max(-1.5, Math.min(1.5, trim - (double) forgiven.invoke(counter) * Settings.Shooter.KA / Settings.Shooter.TRIM_SECONDS));
            if (shot) { if (t - last > 0.6) System.out.printf("%n"); System.out.printf("  %.2f", t); last = t; all++; }
            for (String z : System.getProperty("at", "").split(",")) if (!z.isEmpty() && t > Double.parseDouble(z) - 0.3 && t < Double.parseDouble(z) + 0.6) System.out.printf("%n  %.3f raw %.0f lost %.0f missing %.0f trim %.2f %s", t, rpm, (double) lost.invoke(wheel), (double) missing.invoke(counter), trim, shot ? "COUNT" : "");
        }
        System.out.printf("%n%d counted, trim %.2f%n", all, trim);
    }
}
