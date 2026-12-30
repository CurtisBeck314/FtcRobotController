package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.checks.*;
import java.util.*;
import static tests.Tele.*;

/** Counts what goes wrong in many rounds of "One Ball", also when somebody stops in the middle. ./java.sh -Dslow=18 -Dwire=no tests.Rounds circle 20 [joules] */
public final class Rounds {
    static int rounds, taps, two, none, leftIn, lies, blames, out;
    static String eg = "";
    static final boolean SHOW = Boolean.getBoolean("show"); static int seed;
    static String last() { for (String s : m.screen) if (s.contains("Last:")) return s; return ""; }
    static void tapOnce(Random dice) {
        m.run(0.3 + 3.7 * dice.nextDouble() * dice.nextDouble(), null); if (!Taps.step().equals("READY")) return;
        int before = p.shot, had = p.onBoard; Taps.cross(); Taps.until("OPEN", 3); Taps.until("READY|IDLE", 25); int n = p.shot - before; taps++; if (SHOW) System.out.println(f("  seed %d: tap gave %d, %d were in it, then %s, %s", seed, n, had, Taps.step(), last())); if (n > 1) two++; if (n == 0) none++;
    }
    static void finish(int seed) {
        m.run(1, null); if (Taps.step().equals("IDLE") && p.onBoard > 0) { leftIn++; } if (m.says("THE TRIGGER DIDN'T HOLD")) blames++; rounds++;
    }
    static void play(String what, int seed, double joules) {
        Random dice = new Random(seed * 1000003L); dice.nextDouble(); Taps.begin(seed); p.ballJoules = joules; Taps.fill(4); int inside = p.onBoard; Taps.cross();
        if (what.equals("circle")) {
            int k = seed % 4; if (!Taps.until("READY", 12)) { finish(seed); return; }
            for (int i = 0; i < k; i++) { Taps.cross(); Taps.until("OPEN", 3); Taps.until("READY|IDLE", 25); m.run(0.4, null); }
            Taps.cross(); m.run(0.1 + 1.2 * dice.nextDouble(), null); Taps.tap(b -> m.pad1.b = b); m.run(1.5, null); if (p.onBoard == 0) { rounds++; return; } Taps.cross();
        }
        if (what.equals("stop")) {
            int k = seed % 4; Taps.until("READY", 12); for (int i = 0; i < k; i++) { Taps.cross(); Taps.until("OPEN", 3); Taps.until("READY|IDLE", 25); m.run(0.4, null); }
            m.stop(); m.run(0, null); m = new Match(p); m.init(new OneBallButtons(), 0.5, null); m.start(); m.run(0.5, null); Taps.cross();
        }
        if (what.equals("again")) {       // circle, and then R1 and more balls, though there are still some in it
            int k = seed % 3; Taps.until("READY", 12); for (int i = 0; i < k; i++) { Taps.cross(); Taps.until("OPEN", 3); Taps.until("READY|IDLE", 25); m.run(0.4, null); }
            Taps.cross(); m.run(0.1 + 0.5 * dice.nextDouble(), null); Taps.tap(b -> m.pad1.b = b); m.run(2, null); Taps.fill(4); if (m.says("Balls are still in it")) out++; finish(seed); return;
        }
        if (what.equals("triangle")) {
            int k = seed % 4; Taps.until("READY", 12); for (int i = 0; i < k; i++) { Taps.cross(); Taps.until("OPEN", 3); Taps.until("READY|IDLE", 25); m.run(0.4, null); }
            Taps.tap(b -> m.pad1.y = b); Taps.until("ALL", 3); Taps.until("READY|IDLE", 25);
        }
        Taps.until("READY|IDLE", 12); for (int i = 0; i < 8 && Taps.step().equals("READY"); i++) tapOnce(dice); finish(seed);
    }
    public static void main(String[] a) {
        double joules = a.length > 2 ? Double.parseDouble(a[2]) : 1.5;
        for (seed = 1; seed <= Integer.parseInt(a[1]); seed++) play(a[0], seed, joules);
        System.out.println(f("%-9s slow %s wire %s joules %.1f: %d rounds, %d taps, two %d, nothing %d, says empty but balls in it %d, blames the trigger %d, says balls are still in it %d", a[0], System.getProperty("slow", "0"), System.getProperty("wire", "yes"), joules, rounds, taps, two, none, leftIn, blames, out));
        // A tap that gives nothing is a pity. Two balls, or balls that got forgotten, are what we look for.
        boolean ok = two == 0 && blames == 0 && (a[0].equals("again") ? out == rounds : leftIn * 4 <= rounds) && none * 4 <= Math.max(8, taps);
        System.out.println((ok ? "PASS  " : "FAIL  ") + f("One Ball, %s, slow loops %s, transfer's wire %s: never two balls, and none get forgotten   (%d taps, two %d, nothing %d, forgot %d of %d, blames the trigger %d)", a[0], System.getProperty("slow", "0"), System.getProperty("wire", "yes"), taps, two, none, a[0].equals("again") ? rounds - out : leftIn, rounds, blames));
        System.exit(0);
    }
}
