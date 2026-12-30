package tests;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.*;
import bench.*;
import java.nio.file.*;
import java.util.*;
/** Drives TurretServos directly on the tuned turrets of r3-table.txt. args: healthy 1 21 4, or: fault 1 21 slip 30 */
public class R3 {
    static PretendRobot p; static FakeTurretGears g; static TurretServos t; static double le, re, target, rate; static Random r; static String[] row; static int mark;
    static double[] nom; static int faults, pastCable;
    static String f(String s, Object... a) { return String.format(Locale.US, s, a); }
    static double d(int i) { return Double.parseDouble(row[i]); }
    static void robot(String[] w) {
        row = w; Measured.file = TempFolder.measured(); Measured.forgetAll(); Broken.reset(); PretendRobot.layout = 1; p = new PretendRobot(1); g = p.gears; g.only = 1; p.unconfigure("nothing");
        p.world.things.removeIf(x -> !(x instanceof FakeSpinningServo || x instanceof FakeTurretGears));
        le = d(1); re = d(2); g.mirror = w[3].equals("true"); g.falls = w[4].equals("true"); g.start = d(5); g.low = d(6); g.high = d(7); g.drag = d(8); g.sticky = d(9); g.deaf = d(10); g.lag = d(11); g.top = d(12); g.topPower = d(13);
        nom = new double[]{g.drag, g.sticky, g.deaf, g.lag, g.top, g.topPower};
        Settings.Turret.SERVOS_CHECKED = true; Settings.Turret.USE_SERVO_1 = false; Settings.Turret.USE_SERVO_2 = true; Settings.Turret.WIRE_SOCKET = 0; Settings.Turret.BACKUP_SOCKET = -1;
        Settings.Turret.WIRE_FRONT = d(15); Settings.Turret.WIRE_LOW = d(16); Settings.Turret.WIRE_HIGH = d(17); Settings.Turret.WIRE_CLIMBS_LEFT = w[18].equals("true"); Settings.Turret.SERVO_RIGHT_END = d(19); Settings.Turret.SERVO_LEFT_END = d(20);
        Settings.Turret.SERVO_LEAST_POWER = d(21); Settings.Turret.SERVO_START_POWER = d(22); Settings.Turret.SERVO_TOP_SPEED = d(23); Settings.Turret.SERVO_LATE_SECONDS = d(24); Settings.Turret.SERVO_PULL = d(25); Settings.Turret.SERVO_BRAKING = d(26); Settings.Turret.SERVO_MOST_POWER = d(27);
        Settings.Names.TURRET_SPIN_2_REVERSED = w[28].equals("true");
    }
    static void vary(double rub, double late, double top) { g.drag = nom[0] * rub; g.sticky = nom[1] * rub; g.deaf = nom[2] + late; g.top = nom[4] * top; }
    static double ms = 9; static boolean mix;
    static void once() { double dt = mix ? (r.nextInt(150) == 0 ? 0.1 : 0.003 + 0.045 * r.nextDouble() * r.nextDouble()) : ms / 1000 * (0.85 + 0.3 * r.nextDouble()); double t0 = p.world.t; t.look(p.hub.analog.clone(), 0, true); t.turnTo(target, rate); double used = p.world.t - t0; if (dt > used) p.world.advance(dt - used); }
    static void place(double at) { g.setTurret(at); g.jammed = false; g.frozen[0] = g.frozen[1] = Double.NaN; MatchMemory.turretDegrees = at; MatchMemory.turretSeenMillis = System.currentTimeMillis();
        for (FakeSpinningServo q : p.spinners) q.setPower(0); p.world.advance(0.6); t = new TurretServos(p.map, new ArrayList<>()); p.world.advance(0.6); target = at; rate = 0; go(0.6); far0(); }
    static void far0() { g.farLeft = g.farRight = g.turret(); }
    static void go(double s) { double end = p.world.t + s; while (p.world.t < end) once(); }
    static boolean off() { return !t.canTurn(); }
    static double u(double a, double b) { return a + (b - a) * r.nextDouble(); }
    static double past() { return Math.max(g.farLeft - 180, -90 - g.farRight); }
    static double pastHand() { return Math.max(g.farLeft - le, re - g.farRight); }
    static double L() { return Settings.Turret.SERVO_LEFT_END; } static double R() { return Settings.Turret.SERVO_RIGHT_END; }

    static final String[] KINDS = {"jumps", "small", "wobble1", "wobble2", "wobble3", "wobEndL", "wobEndR", "tinyEndL", "tinyEndR", "sine", "ramp", "flip", "creep"};
    static void act(String k, double secs) {
        double end = p.world.t + secs, c = u(R() + 5, L() - 5), next = 0, t0 = p.world.t, w1 = u(0.3, 6), amp = u(10, 60), f1 = u(0.1, 1.2), v = u(-150, 150), dir = r.nextBoolean() ? 1 : -1; c = target;
        while (p.world.t < end && !off()) { double now = p.world.t; rate = 0;
            switch (k) {
                case "jumps": if (now > next) { target = u(R(), L()); next = now + u(0.05, 1.2); } break;
                case "small": if (now > next) { target = Math.max(R(), Math.min(L(), target + u(-15, 15))); next = now + u(0.05, 0.8); } break;
                case "wobble1": case "wobble2": case "wobble3": case "wobEndL": case "wobEndR": { double a = k.startsWith("wobble") ? k.charAt(6) - '0' : 2; double m = k.equals("wobEndL") ? L() - 1 : k.equals("wobEndR") ? R() + 1 : c; target = m + a * Math.sin(2 * Math.PI * w1 * (now - t0)) + 0.3 * r.nextGaussian(); break; }
                case "tinyEndL": if (now > next) { target = L() - u(0, 6); next = now + u(0.05, 1); } break;
                case "tinyEndR": if (now > next) { target = R() + u(0, 6); next = now + u(0.05, 1); } break;
                case "sine": { double m = Math.max(R() + amp, Math.min(L() - amp, c)); target = m + amp * Math.sin(2 * Math.PI * f1 * (now - t0)); rate = amp * 2 * Math.PI * f1 * Math.cos(2 * Math.PI * f1 * (now - t0)); break; }
                case "ramp": target += v * Math.min(0.05, ms / 1000); rate = v; if (target > L() || target < R()) { v = -v; target = Math.max(R(), Math.min(L(), target)); } break;
                case "flip": if (now > next) { dir = -dir; double a = u(5, 60); target = Math.max(R(), Math.min(L(), c + dir * a)); next = now + u(0.05, 0.35); } break;
                case "creep": target = Math.max(R(), Math.min(L(), target + dir * u(0, 20) * ms / 1000)); if (target >= L() || target <= R()) dir = -dir; rate = 0; break;
            }
            once();
        }
    }
    static List<String[]> table(int from, int to) throws Exception { List<String[]> out = new ArrayList<>(); for (String l : Files.readAllLines(Paths.get("src/tests/r3-table.txt"))) { String[] w = l.trim().split("\\s+"); int s = Integer.parseInt(w[0]); if (s >= from && s < to) out.add(w); } return out; }

    public static void main(String[] a) throws Exception {
        Measured.file = TempFolder.measured(); Broken.rememberSettings(); List<String[]> rows = table(Integer.parseInt(a[1]), Integer.parseInt(a[2]));
        if (a[0].equals("healthy")) { double secs = Double.parseDouble(a[3]); String only = a.length > 4 ? a[4] : "";
            double[][] vs = {{1, 0, 1}, {1.2, 0, 1}, {1, 0.03, 1}, {1.2, 0.03, 0.9}}; String[] names = {"same", "rub+20%", "late+0.03", "both+slow"}; double[] loops = {5, 9, 15, 30, -1};
            Map<String, int[]> byKind = new TreeMap<>(), byVar = new TreeMap<>(); int shown = 0, shownS = 0; Map<String, Integer> why = new TreeMap<>(); double worst = -99;
            for (String[] w : rows) for (int v = 0; v < vs.length; v++) for (double lp : loops) { robot(w); vary(vs[v][0], vs[v][1], vs[v][2]); r = new Random(Integer.parseInt(w[0]) * 1000 + v * 100 + (int) lp); mix = lp < 0; ms = mix ? 12 : lp; place(u(R(), L()));
                for (String k : KINDS) { if (!only.isEmpty() && !k.matches(only)) continue; double t0 = p.world.t; int runs = (int) Math.max(1, secs / 4);
                    for (int q = 0; q < runs; q++) { act(k, 4); int[] c = byKind.computeIfAbsent(k, x -> new int[4]), b = byVar.computeIfAbsent(f("%-10s loop %3.0f", names[v], lp), x -> new int[4]); c[0]++; b[0]++; worst = Math.max(worst, pastHand());
                        if (off()) { double offAt = g.turret(), sp0 = g.speed / -2, volts = p.hub.analog[0], tg0 = target; String why0 = t.getProblem(); boolean st0 = t.isStuck(); if (!st0) go(1); int i = st0 ? 1 : off() ? 2 : 3; c[i]++; b[i]++; if (i != 1 && i != Integer.getInteger("hide", 0) && shown++ < Integer.getInteger("show", 8) || i == 1 && shownS++ < Integer.getInteger("showS", 4)) System.out.println(f("  seed %s %s loop %.0f %s: %s at %.1f turning %.0f, volts %.3f, target %.1f. %s | 1 s later: %s", w[0], names[v], lp, k, i == 1 ? "STUCK" : i == 2 ? "QUIT" : "blink", offAt, sp0, volts, tg0, why0, t.getProblem())); why.merge((i == 3 ? "blink " : i == 1 ? "stuck " : "quit ") + names[v] + " | " + (why0.length() > 38 ? why0.substring(0, 38) : why0), 1, Integer::sum); place(Math.max(R(), Math.min(L(), g.turret() + u(-2, 2)))); } } } }
            for (String k : why.keySet()) System.out.println("   " + why.get(k) + " x " + k);
            int n = 0, s = 0, ww = 0, bl = 0; for (String k : byKind.keySet()) { int[] c = byKind.get(k); n += c[0]; s += c[1]; ww += c[2]; bl += c[3]; System.out.println(f("%-9s %5d x 4 s: stuck %d, other quit %d, blink %d", k, c[0], c[1], c[2], c[3])); }
            for (String k : byVar.keySet()) { int[] c = byVar.get(k); if (c[1] + c[2] + c[3] > 0 && System.getProperty("var") != null) System.out.println(f("   %s %5d x 4 s: stuck %d, other quit %d, blink %d", k, c[0], c[1], c[2], c[3])); }
            System.out.println(f("ALL healthy: %d x 4 s, stuck %d (%.3f%%), other quit %d, blink %d. Farthest past the hand's end %.1f", n, s, 100.0 * s / n, ww, bl, worst));
        }
        if (a[0].equals("quality")) { int per = Integer.parseInt(a[3]); double[][] vs = {{1, 0, 1}, {1.2, 0, 1}, {0.8, 0, 1}, {1, 0.03, 1}, {1.4, 0.03, 0.9}}; double[] loops = {5, 9, 15, 30, -1};
            for (int v = 0; v < vs.length; v++) { double err = 0, worstE = 0, wig = 0, worstW = 0, over = 0; int n = 0, in6 = 0, wiggly = 0, offs = 0; double sumT = 0;
                for (String[] w : rows) for (double lp : loops) { robot(w); vary(vs[v][0], vs[v][1], vs[v][2]); r = new Random(Integer.parseInt(w[0]) * 1000 + v * 100 + (int) lp); mix = lp < 0; ms = mix ? 12 : lp; place(u(R(), L()));
                    for (int i = 0; i < per; i++) { double st = g.turret(), sz = u(1.5, i % 2 == 0 ? 8 : 60) * (r.nextBoolean() ? 1 : -1); target = Math.max(R(), Math.min(L(), st + sz)); double way = Math.signum(target - st); go(0.6); if (Math.abs(g.turret() - target) < 2) in6++; go(0.6); far0(); go(0.6); double e = Math.abs(g.turret() - target), wi = g.farLeft - g.farRight; n++; err += e; worstE = Math.max(worstE, e); wig += wi; worstW = Math.max(worstW, wi); if (wi > 1) wiggly++; if (off()) { offs++; place(Math.max(R(), Math.min(L(), g.turret()))); } } }
                System.out.println(f("quality %s: %d moves, within 2 deg after 0.6 s %.1f%%, off target after 1.8 s %.2f mean %.1f worst, still moves in the last 0.6 s: %.2f mean %.1f worst, more than 1 degree in %.1f%%, switched off %d", Arrays.toString(vs[v]), n, 100.0 * in6 / n, err / n, worstE, wig / n, worstW, 100.0 * wiggly / n, offs)); }
        }
        if (a[0].equals("start")) { int n = 0, bad = 0; Map<String, Integer> why = new TreeMap<>(); String ex = ""; mix = false; ms = 9;
            for (String[] w : rows) { robot(w); r = new Random(1); for (double at = R(); at <= L(); at += 0.5) { place(at); n++; if (off()) { bad++; why.merge(t.getProblem(), 1, Integer::sum); if (ex.length() < 300) ex += f("seed %s at %.1f volts %.3f; ", w[0], at, p.hub.analog[0]); } } }
            System.out.println(f("a program starts with the turret standing at every half degree: %d starts, off %d (%.2f%%) %s %s", n, bad, 100.0 * bad / n, why, ex)); }
        if (a[0].equals("fault")) { String what = a[3]; int per = Integer.parseInt(a[4]); List<double[]> res = new ArrayList<>(); List<String> txt = new ArrayList<>(); double[] loops = {5, 9, 15, 30, -1}; int never = 0, over = 0, overHand = 0; double sum = 0, extra = 0;
            for (String[] w : rows) { r = new Random(Integer.parseInt(w[0]) * 31 + 7); for (int i = 0; i < per; i++) { robot(w); double lp = loops[r.nextInt(5)]; mix = lp < 0; ms = mix ? 12 : lp; double st = r.nextInt(3) == 0 ? (r.nextBoolean() ? L() : R()) : u(R(), L()); place(st);
                double to = r.nextInt(3) == 0 ? (st > 45 ? R() : L()) : r.nextInt(2) == 0 ? (r.nextBoolean() ? L() : R()) : u(R(), L()); 
                if (what.equals("back")) { g.mirror = !g.mirror; to = u(R(), L()); if (Math.abs(to - st) < 3) to = st > 45 ? st - 20 : st + 20; }
                boolean moving = r.nextInt(3) == 0; double t0, when = what.equals("back") ? 0 : u(0, 1.2); target = to; go(when);
                double at = g.turret(), sp = -g.speed / 2; far0(); if (what.equals("freeze")) g.frozen[0] = p.hub.analog[0]; if (what.equals("jam")) g.jammed = true; if (what.equals("slip")) g.start = (g.start + (r.nextBoolean() ? 1 : -1) * u(20, 170) + 360) % 360;
                t0 = p.world.t; double offAt = -1; if (what.equals("freeze") && r.nextBoolean()) target = u(R(), L());
                double tt = target; while (p.world.t < t0 + 4) { once(); if (off() && offAt < 0) offAt = p.world.t - t0; if (moving && r.nextInt(60) == 0) target = u(R(), L()); }
                double pa = past(), ph = pastHand(); if (offAt < 0) never++; else sum += offAt; if (pa > 0) over++; if (ph > 0) overHand++; double run = Math.max(g.farLeft - at, at - g.farRight); extra = Math.max(extra, run);
                res.add(new double[]{pa, res.size()}); txt.add(f("%6.1f past 180/-90 (%.1f past hand): seed %s loop %.0f from %.0f to %.0f, %s at %.0f turning %.0f, then target %.0f%s: went %.0f to %.0f, off after %.2f s, power %.2f. %s", pa, ph, w[0], lp, st, to, what, at, sp, tt, moving ? " moving" : "", g.farRight, g.farLeft, offAt, t.getPower(), t.getProblem())); } }
            res.sort((x, y) -> Double.compare(y[0], x[0])); double[] v = res.stream().mapToDouble(x -> x[0]).toArray();
            faults = v.length; pastCable = over; System.out.println(f("%s: %d runs, past 180/-90 %d (%.1f%%), past the hand's end %d (%.1f%%), worst %.0f, 95%% worst %.0f, never off %d, off after %.2f s on average", what, v.length, over, 100.0 * over / v.length, overHand, 100.0 * overHand / v.length, v[0], v[v.length / 20], never, sum / Math.max(1, v.length - never)));
            for (int i = 0; i < Math.min(a.length > 5 ? Integer.parseInt(a[5]) : 6, v.length); i++) System.out.println(txt.get((int) res.get(i)[1]));
        }
    }
}
