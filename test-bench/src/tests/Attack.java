package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.checks.TurretTune;
import org.firstinspires.ftc.teamcode.robot.*;
import java.lang.reflect.*;
import java.util.*;

/** Tries to break Turret Tune. */
public class Attack {
    static double num(String n) throws Exception { Field f = TurretTune.class.getDeclaredField(n); f.setAccessible(true); return ((Number) f.get(Tune.m.op)).doubleValue(); }
    static String step() throws Exception { Field f = TurretTune.class.getDeclaredField("step"); f.setAccessible(true); return "" + f.get(Tune.m.op); }
    static double off() throws Exception { return num("angle") - Tune.g.turret(); }

    public static void main(String[] a) throws Exception {
        Measured.file = TempFolder.measured(); Broken.rememberSettings();
        int n = Integer.parseInt(a[1]);
        switch (a[0]) {
            case "quiet": quiet(n, Double.parseDouble(a[2]), Double.parseDouble(a[3])); break;
            case "frozen": frozen(n, a.length > 2 ? a[2] : ""); break;
            case "slow": slow(n); break;
            case "short": shortSweep(n); break;
        }
    }

    /** The hub goes quiet at a random moment in Part 2. Afterward, does the program still know where the turret is? */
    static void quiet(int n, double shortest, double longest) throws Exception {
        int wrongAngle = 0, cable = 0, keepsTurning = 0, ran = 0, wouldRun = 0;
        for (int i = 0; i < n; i++) {
            Tune.robot(i % 40 + 1); Random d = new Random(77 + 31 * i); Tune.byHand();
            Tune.g.farLeft = Tune.g.farRight = 0; Tune.triangle();
            double when = 6 + 90 * d.nextDouble(), q = shortest + (longest - shortest) * d.nextDouble();
            Tune.m.runUntil(when, () -> false);
            // wait until it moves fast, that's the worst moment
            Tune.m.runUntil(20, () -> Math.abs(Tune.g.speed / 2) > 150);
            String at = step(); double v = Tune.g.speed / 2, from = Tune.g.turret();
            Tune.p.hub.silence(q); Tune.rest(q + 4); ran++;
            double o = off(); String now = step();
            boolean turning = Math.abs(Tune.g.speed / 2) > 20 && now.equals("STOPPED");
            if (now.equals("STOPPED") || now.equals("HAND")) {
                boolean bad = now.equals("STOPPED") && Math.abs(o) > 20;
                if (bad) { wrongAngle++; if (wrongAngle < 6) System.out.printf("turret %d, quiet %.2f s in %s at %.0f deg turning %.0f: now %s, screen says %.0f, really %.0f%n", i % 40 + 1, q, at, from, v, now, num("angle"), Tune.g.turret()); }
            }
            if (turning) { keepsTurning++; if (keepsTurning < 4) System.out.printf("  STILL TURNING %.0f deg/s, 4 s after %.2f s of quiet, %s, power %.2f, at %.0f%n", Tune.g.speed / 2, q, now, Tune.p.spinners[1].power, Tune.g.turret()); }
            if (!Tune.cableFine()) { cable++; if (cable < 6) System.out.printf("  CABLE: turret %d, quiet %.2f s in %s at %.0f deg turning %.0f, went %.0f to %.0f, ends %.0f %.0f%n", i % 40 + 1, q, at, from, v, Tune.g.farRight, Tune.g.farLeft, Tune.rightEnd, Tune.leftEnd); }
            Tune.m.stop();
        }
        System.out.printf("quiet %.2f to %.2f s: %d runs, screen angle wrong after the stop %d, still turning %d, cable hit %d%n", shortest, longest, ran, wrongAngle, keepsTurning, cable);
    }

    static void frozen(int n, String only) throws Exception {
        TreeMap<String, int[]> count = new TreeMap<>(); TreeMap<String, Double> worst = new TreeMap<>();
        for (int i = 0; i < n; i++) {
            Tune.robot(i % 40 + 1); Random d = new Random(5 + 17 * i); Tune.byHand(); Tune.g.farLeft = Tune.g.farRight = 0; Tune.triangle();
            double when = only.equals("LEAST") ? 5.9 + 14 * d.nextDouble() : 5.5 + 95 * d.nextDouble() * d.nextDouble(); Tune.m.runUntil(when, () -> false);
            String at = step(); if (at.equals("DONE")) { Tune.m.stop(); continue; }
            double from = Tune.g.turret(), v = Tune.g.speed / 2; Tune.g.frozen[0] = Tune.p.hub.analog[0]; Tune.m.runUntil(20, () -> Tune.m.says("NEXT")); Tune.rest(2);
            double past = Math.max(Tune.g.farLeft - Tune.leftEnd, Tune.rightEnd - Tune.g.farRight);
            if (past > 0) System.out.printf("  turret %d, wire sticks in %s at %.0f deg turning %.0f: went %.0f to %.0f, ends %.0f %.0f. %s%n", i % 40 + 1, at, from, v, Tune.g.farRight, Tune.g.farLeft, Tune.rightEnd, Tune.leftEnd, Tune.m.screen.get(0));
            int[] c = count.computeIfAbsent(at, k -> new int[2]); c[0]++; if (past > 0) c[1]++; worst.merge(at, past, Math::max);
            Tune.m.stop();
        }
        for (String s : count.keySet()) System.out.printf("wire sticks in %-10s %4d runs, past the end of the cable %3d, the farthest %.0f degrees past%n", s, count.get(s)[0], count.get(s)[1], worst.get(s));
    }

    static void slow(int n) throws Exception {
        for (double ms : new double[]{0, 10, 20, 35}) {
            Match.SLOW = ms; int good = 0, cable = 0; double time = 0, near = 99; Map<String, Integer> said = new TreeMap<>();
            for (int i = 1; i <= n; i++) {
                Tune.robot(i); Tune.byHand(); if (!Tune.m.says("Then press TRIANGLE")) { said.merge("PART 1: " + Tune.screen(), 1, Integer::sum); Tune.m.stop(); continue; }
                time += Tune.go(400)[0]; if (Tune.m.says("GOOD. The turret")) good++; else said.merge(Tune.m.screen.get(0), 1, Integer::sum);
                near = Math.min(near, Math.min(Tune.leftEnd - Tune.g.farLeft, Tune.g.farRight - Tune.rightEnd)); if (!Tune.cableFine()) cable++; Tune.m.stop();
            }
            System.out.printf("loops of about %.0f ms: %d of %d good, %.0f s, cable hit %d, closest to an end %.1f degrees %s%n", ms + 5, good, n, time / n, cable, near, said);
        }
        Match.SLOW = 0;
    }

    /** The hand stops early on the left side. */
    static void shortSweep(int n) throws Exception {
        for (double left : new double[]{45, 60, 70, 90, 110, 130}) {
            int ready = 0, mirrored = 0, good = 0;
            for (int i = 1; i <= n; i++) {
                Tune.robot(i); double real = Tune.leftEnd; Tune.leftEnd = left; Tune.byHand(); Tune.leftEnd = real;
                if (Tune.m.says("Then press TRIANGLE")) { ready++; Tune.hand(20, false); if (num("angle") < 0) mirrored++; Tune.hand(0, false); Tune.go(400); if (Tune.m.says("GOOD. The turret")) good++; }
                Tune.m.stop();
            }
            System.out.printf("hand goes only %.0f left: starts Part 2 %d of %d, left and right swapped %d, says GOOD %d%n", left, ready, n, mirrored, good);
        }
    }
}
