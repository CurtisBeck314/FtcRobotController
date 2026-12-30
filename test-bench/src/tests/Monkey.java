package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.checks.TurretTune;
import org.firstinspires.ftc.teamcode.robot.*;
import java.util.*;
import static tests.Tune.*;

/** A monkey with a gamepad and two hands. args: kind from to */
public class Monkey {
    static Object get(String name) { try { java.lang.reflect.Field x = TurretTune.class.getDeclaredField(name); x.setAccessible(true); return x.get(m.op); } catch (Exception e) { return null; } }
    static String step() { return String.valueOf(get("step")); }
    static boolean running(String s) { return !s.equals("HAND") && !s.equals("DONE") && !s.equals("STOPPED"); }
    static final boolean V = Boolean.getBoolean("v");
    static List<String> log = new ArrayList<>(), bad = new ArrayList<>(); static Map<String, Integer> tally = new TreeMap<>(), counts = new TreeMap<>();
    static void log(String s) { log.add(f("%7.2f %-9s %4.0f  ", p.world.t, step(), g.turret()) + s); }
    static void bad(String kind, String s) { if (bad.contains(kind)) return; bad.add(kind); tally.merge(kind, 1, Integer::sum); log("BAD " + kind + ": " + s); }
    static void count(String s) { counts.merge(s, 1, Integer::sum); }
    static boolean strong; static double strongSpeed, touchedAt = -9, yAt = -9, notRunningSince, lastPushed = -9; static boolean op; static String lastStep = "";
    /** a hand that's stronger than the servo */
    static void watchers() {
        final FakeTurretGears gg = g; final PretendRobot pp = p;
        p.world.things.add(dt -> {
            if (strong) { gg.servo += (-2 * strongSpeed - gg.speed) * dt; gg.speed = -2 * strongSpeed; }
            if (strong || gg.hand != 0) touchedAt = pp.world.t;
            // the chain stops hands
            if (gg.turret() > leftEnd + 2 && (gg.hand < 0 || strong && strongSpeed > 0)) { gg.hand = 0; gg.speed = 0; strongSpeed = 0; }
            if (gg.turret() < rightEnd - 1.5 && (gg.hand > 0 || strong && strongSpeed < 0)) { gg.hand = 0; gg.speed = 0; strongSpeed = 0; }
            double t = gg.turret(), pw = pp.spinners[1].power; boolean push = !Double.isNaN(pw) && Math.abs(pw) > 0.02;
            if (push) lastPushed = pp.world.t;
            if ((t > 180 || t < -90) && pp.world.t - lastPushed < 0.4 && !(gg.hand != 0) && !strong) bad("PAST", f("turret %.1f, power %.2f, hand touched it %.2f s ago", t, pw, pp.world.t - touchedAt));
            if (push && op) { String s = step(); if (!running(s) && pp.world.t - notRunningSince > 0.05) bad("POWER WHILE NOT RUNNING", f("%s power %.2f", s, pw)); }
            if (push && !op && pp.world.t - notRunningSince > 0.05) bad("POWER WITHOUT PROGRAM", f("%.2f", pw));
        });
    }
    static double circleAt = -1;
    /** one bit of time, with the checks that need the program */
    static void go1(double s) {
        double end = p.world.t + s;
        while (p.world.t < end) {
            m.run(0.004, null); String now = step();
            if (m.pad1.y) yAt = p.world.t;
            if (!running(now) && running(lastStep) || lastStep.isEmpty()) notRunningSince = p.world.t;
            if (running(now) && !running(lastStep) && !lastStep.isEmpty()) { count("part2"); if (p.world.t - yAt > 0.1) bad("STARTED BY ITSELF", f("triangle was %.2f s ago", p.world.t - yAt)); }
            if (now.equals("DONE") && !lastStep.equals("DONE")) { count(m.says("GOOD. The") ? "GOOD" : "not good"); if (m.says("GOOD. The turret")) checkGood(); }
            if (now.equals("STOPPED") && !lastStep.equals("STOPPED")) { count("stopped: " + String.valueOf(get("result")).replaceAll("[0-9.]+", "#")); log("  " + get("result")); }
            lastStep = now;
            if (m.pad1.b && !m.pad1.start) { if (circleAt < 0) circleAt = p.world.t; } else circleAt = -1;
            if (circleAt > 0 && p.world.t - circleAt > 0.3 && !(p.spinners[1].power == 0 || limp())) bad("CIRCLE", f("power %.2f %.2f s after circle", p.spinners[1].power, p.world.t - circleAt));
        }
    }
    static double frontOff() { double v = g.low + (g.high - g.low) * (((g.start + 130) / 360) % 1); return Math.IEEEremainder((Settings.Turret.WIRE_FRONT - v) / (g.high - g.low) * 180, 180); }
    static String saved() { return f("front off %.1f, climbsLeft %s (really %s), right %.0f (%.0f) left %.0f (%.0f), top %.0f (%.0f), late %.3f (%.3f), rev2 %s; it thinks %.0f really %.0f", frontOff(), Settings.Turret.WIRE_CLIMBS_LEFT, g.falls, Settings.Turret.SERVO_RIGHT_END, rightEnd, Settings.Turret.SERVO_LEFT_END, leftEnd, Settings.Turret.SERVO_TOP_SPEED, g.top / 2 / (g.topPower - g.drag) * (1 - g.drag), Settings.Turret.SERVO_LATE_SECONDS, g.deaf + g.lag, Settings.Names.TURRET_SPIN_2_REVERSED, MatchMemory.turretDegrees, g.turret()); }
    static void checkGood() {
        String s = saved(); log("GOOD: " + s + " | " + screen());
        boolean warned = m.says("degrees away from where you held it still");
        if (Settings.Turret.WIRE_CLIMBS_LEFT != g.falls) bad("GOOD BUT MIRRORED" + (warned ? " (warned)" : ""), s);
        else if (Math.abs(frontOff()) > 6) bad("GOOD BUT FRONT OFF" + (warned ? " (warned)" : ""), s);
        else if (Settings.Turret.SERVO_RIGHT_END > -45 || Settings.Turret.SERVO_LEFT_END < 110) bad("GOOD BUT SMALL RANGE", s);
        if (Settings.Turret.SERVO_RIGHT_END + (Settings.Turret.WIRE_CLIMBS_LEFT == g.falls ? 0 : 0) < rightEnd + 3 || Settings.Turret.SERVO_LEFT_END > leftEnd - 3) bad("GOOD BUT PAST THE ENDS", s);
        if (Math.abs(MatchMemory.turretDegrees - g.turret()) > 8 && Settings.Turret.WIRE_CLIMBS_LEFT == g.falls && Math.abs(frontOff()) < 6) bad("GOOD BUT HALF TURN", s);
    }
    static void tap(String b, double s) { log("press " + b); set(b, true); go1(s); set(b, false); go1(0.05); }
    static void set(String b, boolean on) { switch (b) { case "cross": m.pad1.a = on; break; case "circle": m.pad1.b = on; break; case "square": m.pad1.x = on; break; case "triangle": m.pad1.y = on; break; case "left": m.pad1.dpad_left = on; break; case "right": m.pad1.dpad_right = on; break; case "up": m.pad1.dpad_up = on; break; case "options": m.pad1.start = on; break; case "options+circle": m.pad1.start = on; m.pad1.b = on; break; } }
    static final String[] BUTTONS = {"cross", "circle", "square", "triangle", "left", "right", "up", "cross", "triangle", "triangle", "options"};
    /** The hand turns it to there. */
    static void move(double to, double v, boolean marks, boolean st) {
        log(f("hand to %.0f, %.0f fast%s%s", to, v, marks ? ", with cross at the front" : "", st ? ", strong" : "")); double way = Math.signum(to - g.turret()), end = p.world.t + 6, late = between(0.03, 0.25), pressAt = 9e9; boolean before = g.turret() * way < 0;
        while ((to - g.turret()) * way > 1 && p.world.t < end) {
            double sp = Math.min(v, 6 * Math.abs(to - g.turret()) + 6); if (st) { strong = true; strongSpeed = way * sp; } else g.hand = -2 * way * sp;
            if (marks && before && g.turret() * way > 0) { before = false; pressAt = p.world.t + late; }
            m.pad1.a = p.world.t > pressAt && p.world.t < pressAt + 0.1; go1(0.01);
        }
        g.hand = 0; strong = false; m.pad1.a = false; go1(0.2);
    }
    static void programOn(double init) { log(f("INIT %.2f s", init)); m = new Match(p); lastStep = ""; m.init(new TurretTune(), init, null); m.start(); op = true; notRunningSince = p.world.t; go1(0.1); }
    static void programOff() { log("STOP"); if (V) log.add("      screen: " + screen()); m.stop(); op = false; notRunningSince = p.world.t; }
    static void coast(double s) { double e = p.world.t + s; while (p.world.t < e) p.world.advance(0.01); }

    public static void main(String[] args) throws Exception {
        Measured.file = TempFolder.measured(); Broken.rememberSettings(); String kind = args[0]; int from = Integer.parseInt(args[1]), to = Integer.parseInt(args[2]);
        for (int seed = from; seed < to; seed++) {
            log.clear(); bad.clear(); strong = false; op = false; touchedAt = yAt = lastPushed = -9; circleAt = -1; robot(seed + 1); dice = new Random(seed * 7919L + 13); lastStep = "";
            g.setTurret(between(-60, 150)); watchers(); boolean hands = kind.contains("strong"), plug = kind.contains("plug"), lazy = kind.contains("lazy");
            try { programOn(between(0.05, 2)); if (kind.contains("random")) random(hands, plug); else plan(kind, hands, plug, lazy); programOff(); coast(0.5); }
            catch (RuntimeException e) { java.io.StringWriter w = new java.io.StringWriter(); e.printStackTrace(new java.io.PrintWriter(w)); bad("CRASH", w.toString().substring(0, Math.min(600, w.toString().length()))); }
            if (!bad.isEmpty() || V) { System.out.println("==== seed " + seed + " " + bad); if (V || tally.get(bad.get(0)) <= Integer.getInteger("show", 2)) for (String s : log.subList(Math.max(0, log.size() - Integer.getInteger("lines", 60)), log.size())) System.out.println("   " + (s.length() > 700 ? s.substring(0, 700) : s)); }
        }
        System.out.println(kind + " " + (to - from) + " runs; bad: " + tally + "\n   " + counts);
    }
    /** anything, in any order */
    static void random(boolean hands, boolean plug) {
        int n = 60 + dice.nextInt(60);
        for (int i = 0; i < n; i++) {
            double r = dice.nextDouble();
            if (r < 0.25) tap(BUTTONS[dice.nextInt(BUTTONS.length)], between(0.02, 0.4));
            else if (r < 0.45) move(dice.nextBoolean() ? leftEnd : rightEnd, between(40, 350), dice.nextInt(3) > 0, false);
            else if (r < 0.55) move(between(rightEnd, leftEnd), between(20, 350), dice.nextBoolean(), hands && dice.nextBoolean());
            else if (r < 0.70) { move(between(-1.5, 1.5), between(40, 200), false, false); if (dice.nextInt(3) > 0) tap("cross", 0.1); if (dice.nextInt(2) > 0) tap("triangle", 0.1); }
            else if (r < 0.90) go1(dice.nextInt(3) == 0 ? between(5, 60) : between(0.1, 3));
            else if (r < 0.92 && plug) { log("plug out"); g.wires = false; }
            else if (r < 0.97 && plug) { log("plug in"); g.wires = true; }
            else if (r > 0.99) { programOff(); if (dice.nextBoolean()) coast(between(0, 3)); programOn(between(0.05, 2)); }
        }
    }
    /** Mostly does what the screen says, but hurried, with accidents */
    static void plan(String kind, boolean hands, boolean plug, boolean lazy) {
        double accident = 0.12, end = p.world.t + 500;
        double shortL = lazy ? between(60, leftEnd) : leftEnd, shortR = lazy ? between(rightEnd, -5) : rightEnd; boolean marks = dice.nextInt(4) > 0; double goodAt = -1;
        while (p.world.t < end) {
            if (!g.wires && dice.nextInt(3) == 0) { log("plug in"); g.wires = true; }
            if (dice.nextDouble() < accident) {
                int what = dice.nextInt(8);
                if (what < 3) tap(BUTTONS[dice.nextInt(BUTTONS.length)], between(0.02, 0.4));
                else if (what == 3) move(between(rightEnd, leftEnd), between(20, 400), false, hands);
                else if (what == 4 && hands) { log("a strong hand holds it"); strong = true; strongSpeed = 0; go1(between(0.2, 6)); strong = false; }
                else if (what == 5 && plug) { log("plug out"); g.wires = false; go1(between(0, 3)); if (dice.nextBoolean()) { log("plug in"); g.wires = true; } }
                else if (what == 6 && dice.nextInt(3) == 0) { programOff(); coast(between(0, 2)); programOn(between(0.05, 2)); }
                else if (what == 7 && hands) { double v = (dice.nextBoolean() ? 1 : -1) * between(20, 300); log(f("a strong push, %.0f", v)); strong = true; strongSpeed = v; go1(between(0.05, 0.8)); strong = false; }
                continue;
            }
            if (running(step())) { go1(between(0.5, 6)); continue; }
            if (step().equals("DONE")) { if (goodAt < 0) goodAt = p.world.t; if (dice.nextInt(3) == 0) return; }
            String s = screen(); double v = between(60, dice.nextInt(4) == 0 ? 450 : 220);
            if (s.contains("Then press TRIANGLE")) { tap("triangle", between(0.03, 0.3)); go1(1); }
            else if (s.contains("NEXT: Point it exactly straight")) { move(between(-1.5, 1.5), v, false, false); go1(0.3); tap("cross", 0.1); }
            else if (s.contains("NEXT: Point it to the front")) move(between(-8, 8), v, false, false);
            else if (s.contains("press D-pad left")) { move(g.turret() + between(12, 50), v, false, false); tap("left", 0.1); }
            else if (s.contains("NEXT: Hands off")) go1(0.5);
            else if (s.contains("Press STOP, start again")) { programOff(); programOn(between(0.05, 2)); }
            else { move(g.turret() > 40 ? shortR : shortL, v, marks, false); }
        }
    }
}
