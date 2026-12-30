package tests;
import bench.*;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.opmodes.*;
import org.firstinspires.ftc.teamcode.robot.*;
import org.firstinspires.ftc.teamcode.shared.*;
import java.util.*;

/** Whole matches with a tuned turret: Auto, TeleOp, the next match with and without power off. Properties: quiet, hits, volts, aimsw, holdA, coast */
public class Whole {
    static String f(String s, Object... a) { return String.format(Locale.US, s, a); }
    static boolean on(String s) { return System.getProperty(s) != null; }
    static double num(String s, double d) { return Double.parseDouble(System.getProperty(s, "" + d)); }
    static PretendRobot p; static FakeTurretGears g; static Match m; static Random r; static int seed; static String where = "";
    static final Map<String, Integer> count = new TreeMap<>(); static final Map<String, String> eg = new TreeMap<>();
    static void add(String k, String e) { count.merge(k, 1, Integer::sum); eg.putIfAbsent(k, e); }
    static boolean lied, off, past; static double far1, far2, offSince; static double travel, lastT; static double jolt;
    static List<String> log = new ArrayList<>(); static boolean shown;
    static String pw(Robot b, String n) { Object pu = Bot.get(Bot.get(b.turret, "spinners"), "pusher"); return f("%.2f", (Double) Bot.get(pu, n)); }
    static void newProgram() { shown = false; log.clear();  lied = off = past = false; far1 = -999; far2 = 999; offSince = -1; }
    static void watch() {
        Robot b = Bot.of(m.op); double real = g.turret(), thinks = Math.toDegrees(b.turret.getAngle());
        far1 = Math.max(far1, real); far2 = Math.min(far2, real); travel += Math.abs(real - lastT); lastT = real;
        boolean can = !b.turret.isBroken(); boolean aim = Settings.Switches.TURRET_AIM;
        if (can && Math.abs(thinks - real) > 110 && !lied) { lied = true; add(where + " SURE BUT WRONG", f("seed %d at %.1f s thinks %.0f really %.0f", seed, m.time(), thinks, real)); }
        if (!can) { if (offSince < 0) offSince = m.time(); } else offSince = -1;
        if (on("trace")) { log.add(f("%.3f real %.1f thinks %.1f rate %.0f target %.1f trate %.0f power %.3f nudge %s should %s from %s hub %s", m.time(), real, thinks, Math.toDegrees(b.turret.getRate()), Math.toDegrees(b.turret.getTarget()), Math.toDegrees((Double) Bot.get(b.turret, "targetRate")), Bot.get(Bot.get(b.turret, "spinners"), "power"), pw(b, "nudge"), pw(b, "shouldHave"), pw(b, "pushedFrom"), p.hub.silent() + "" + p.hub2.silent())); if (log.size() > 90) log.remove(0); if (!can && !shown && m.time() > 0.5) { shown = true; System.out.println(where + " seed " + seed + " sticky " + g.sticky + " drag " + g.drag + " least " + Settings.Turret.SERVO_LEAST_POWER + " start " + Settings.Turret.SERVO_START_POWER + " top " + Settings.Turret.SERVO_TOP_SPEED + " " + b.turret.getProblem()); for (String q : log) System.out.println("   " + q); } }
        jl.add(f("%.4f dt %.3f real %.1f thinks %.1f rate %.0f target %.1f power %.3f", m.time(), m.time() - jt, real, thinks, Math.toDegrees(b.turret.getRate()), Math.toDegrees(b.turret.getTarget()), Bot.get(Bot.get(b.turret, "spinners"), "power"))); jt = m.time(); if (jl.size() > 70) jl.remove(0);
        if (b.turret.getProblem().matches("(?s).*(jumped|wrong way).*") && !js) { js = true; System.out.println("JUMP " + where + " seed " + seed + " top " + Settings.Turret.SERVO_TOP_SPEED + " volts " + p.hub); for (String q : jl) System.out.println("  J " + q); } if (!b.turret.getProblem().matches("(?s).*(jumped|wrong way).*")) js = false;
        if (!can && !off && m.time() - offSince > 1.5) { off = true; add(where + " OFF: " + b.turret.getProblem().replaceAll("about -?\\d+", "about N").replaceAll("(LEFT|RIGHT)", "SIDE"), f("seed %d at %.1f s, really at %.0f, thinks %.0f, mem %s", seed, offSince, real, thinks, MatchMemory.turretDegrees)); }
        if ((real > 180 || real < -90) && !past) { past = true; add(where + " PAST THE CABLE", f("seed %d at %.1f s, really %.0f thinks %.0f", seed, m.time(), real, thinks)); }
    }
    static void loop(double seconds) { double end = p.world.t + seconds; while (p.world.t < end - 1e-9) { m.run(0.001, null); m.thinking = r.nextInt(150) == 0 ? 0.1 : 0.002 + 0.03 * r.nextDouble() * r.nextDouble(); watch(); } }
    static void hands(com.qualcomm.robotcore.hardware.Gamepad q) {     // a wild driver
        Broken.mash(q, r); q.start = false; if (!on("aimsw")) q.back = false; q.y = r.nextInt(12) == 0; if (r.nextInt(3) == 0) { q.right_trigger = 0; } }
    static double x0, y0, d0; static boolean red;
    static void auto() {
        where = "Auto"; newProgram(); p.chassis.shoveX = p.chassis.shoveY = 0; p.world.advance(1); double[] at = Settings.Auto.START_FIRST; double s = red ? 1 : -1; p.setAlliance(red); p.place(s * at[0], s * at[1], at[2] + (red ? 0 : 180)); p.onBoard = 4; p.floor.clear(); Try.garden(p, red);
        m = new Match(p); MainAuto a = new MainAuto(); Try.choose(m, a, red, r.nextInt(4)); if (on("holdA")) hold(); m.start(); double end = p.world.t + 30 - (on("short") ? 25 * r.nextDouble() : 0); while (p.world.t < end) { trouble(); loop(0.4); }
        add("Auto runs", ""); finish();
    }
    static void loop2(double seconds) { double end = p.world.t + seconds; while (p.world.t < end - 1e-9) { m.thinking = r.nextInt(150) == 0 ? 0.1 : 0.002 + 0.03 * r.nextDouble() * r.nextDouble(); m.run(0.001, null); } }
    static void hold() { m.pad1.a = true; for (int i = 0; i < 70; i++) m.initStep(); m.pad1.a = false; for (int i = 0; i < 5; i++) m.initStep(); }
    static void trouble() {
        if (on("hits") && r.nextInt(8) == 0) { p.chassis.shoveX = 300 * (r.nextDouble() - 0.5); p.chassis.shoveY = 300 * (r.nextDouble() - 0.5); p.chassis.w += 6 * (r.nextDouble() - 0.5); g.speed += 600 * (r.nextDouble() - 0.5); } else p.chassis.shoveX = p.chassis.shoveY = 0;
        double q = num("quiet", 0); if (q > 0 && r.nextInt(20) == 0) { double t = 0.05 + (q - 0.05) * r.nextDouble(); (r.nextBoolean() ? p.hub : p.hub2).silence(t); if (r.nextInt(4) == 0) p.hub2.silence(t); }
    }
    static void finish() {
        if (on("stopFast")) { double end = p.world.t + 8; while (p.world.t < end && Math.abs(g.speed / 2) < 150) loop(0.02); }
        double rate = -g.speed / 2, a0 = g.turret(); m.op.stop(); if (on("coast")) p.world.advance(0.12); p.betweenPrograms(); p.mustBeStill = true;
        p.chassis.shoveX = p.chassis.shoveY = 0; add("ended", ""); ends.add(where + f(" %.0f", g.turret()));  if (Math.abs(rate) > 100) add("ended turning over 100", ""); g.speed *= 1; last = a0; lastRate = rate; }
    static List<String> jl = new ArrayList<>(); static double jt; static boolean js;
    static double last, lastRate; static List<String> ends = new ArrayList<>();
    static void tele(String name, double seconds) {
        where = name; newProgram(); m = new Match(p); MainTeleOp t = new MainTeleOp(); m.init(t, 1.5, null); if (on("holdA")) { boolean ask = m.says("hold A for a second"); double th = Math.toDegrees(Bot.of(t).turret.getAngle()), re = g.turret(); hold(); if (Math.abs(th - re) > 60 || Math.abs(Math.toDegrees(Bot.of(t).turret.getAngle()) - re) > 60) System.out.println(f("seed %d before A: really %.0f, says %.0f, asked %s. After A says %.0f. mem %.0f", seed, re, th, ask, Math.toDegrees(Bot.of(t).turret.getAngle()), last)); } m.start(); loop(0.1);
        Robot b = Bot.of(t); if (!b.turret.isBroken()) add(name + " starts sure", ""); else add(name + " STARTS OFF", f("seed %d stopped at %.0f turning %.0f, now at %.0f, mem %s, %s", seed, last, lastRate, g.turret(), MatchMemory.turretDegrees, b.turret.getProblem()));
        double end = p.world.t + seconds; while (p.world.t < end) { p.onBoard = Math.max(p.onBoard, r.nextInt(5)); hands(m.pad1); trouble(); if (on("pinpoint")) p.pinpoint.fault = null; loop(0.4);
            if (p.chassis.x * p.chassis.x > 65 * 65) p.place(-30, -40, 90 * r.nextInt(4)); }
        m.pad1.copy(new com.qualcomm.robotcore.hardware.Gamepad()); if (on("aimsw")) Settings.Switches.TURRET_AIM = true; add(name + " runs", ""); finish();
    }
    static void later() { MatchMemory.savedAtMillis -= 11 * 60000L; try { java.lang.reflect.Field q = MatchMemory.class.getField("turretSeenMillis"); q.setLong(null, q.getLong(null) - 11 * 60000L); } catch (Exception e) { } p.world.advance(5); }
    static void powerOff() { MatchMemory.forget(); try { Thread.sleep(150); MatchMemory.class.getField("turretSeenMillis").setLong(null, 0); } catch (Exception e) { } p.world.advance(5); }
    static void place(double deg) { double a = g.farLeft, b = g.farRight; g.setTurret(deg); }

    public static void main(String[] a) throws Exception {
        Measured.file = TempFolder.measured(); new PretendRobot(0); Broken.rememberSettings(); int from = Integer.parseInt(a[0]), to = Integer.parseInt(a[1]);
        for (seed = from; seed < to; seed++) { r = new Random(seed * 77 + 5); if (!After.tune(seed)) { System.out.println("seed " + seed + " not tuned"); continue; }
            p = Tune.p; g = Tune.g; p.broken.clear(); red = seed % 2 == 0; p.world.battery.restVolts = num("volts", 13); if (on("volts")) g.top *= 0.85; p.weight = -1000; p.partPowerSilencesHub = !on("nosilence");
            if (on("still")) { Settings.Turret.HOLD_TURRET_STILL = true; }
            if (on("lean")) { int n = 0, rip = 0; double worst = -999; String at = ""; for (double d = 95; d < 161; d += 5) { After.place(d, d); m = new Match(p); After.Aim t = new After.Aim(); m.init(t, 1, null); boolean ask = m.says("hold A for a second"); hold(); double says = Math.toDegrees(t.robot.turret.getAngle()); m.start(); t.target = 100; loop2(3); n++; if (g.farLeft > 180) { rip++; worst = Math.max(worst, g.farLeft); if (at.isEmpty()) at = f("e.g. really %.0f, asked %s, after A says %.0f, went to %.0f", d, ask, says, g.farLeft); } m.stop(); }
                System.out.println(f("seed %d: turret right, A held in INIT, then aim at 100 left: past the cable %d of %d, farthest %.0f %s", seed, rip, n, worst, at)); continue; }
            if (on("rest")) { int n = 0, bad = 0; double worstOff = 0; String at = ""; for (int side = -1; side <= 1; side += 2) for (double d = 1.1; d < 3.2; d += 0.3) for (double st : new double[]{33, 100}) { After.place(st, st); After.op = null; m = new Match(p); After.Aim t = new After.Aim(); m.init(t, 1, null); t.target = st; m.start(); loop2(0.5); t.target = Math.toDegrees(t.robot.turret.getAngle()) + side * d; double said = t.target; loop2(8); n++; if (t.robot.turret.isBroken()) { bad++; if (at.isEmpty()) at = f(" e.g. %.1f from its target: %s", said - Math.toDegrees(t.robot.turret.getAngle()), t.robot.turret.getProblem()); } worstOff = Math.max(worstOff, Math.abs(said - Math.toDegrees(t.robot.turret.getAngle()))); m.stop(); }
                System.out.println(f("seed %d drag %.3f sticky %.3f START %.2f: a small move, then 8 s of standing: off in %d of %d, ended at most %.1f away %s", seed, g.drag, g.sticky, Settings.Turret.SERVO_START_POWER, bad, n, worstOff, at)); continue; }
            if (on("scan")) { int n = 0, bad = 0; String at = ""; for (double d = -70; d < 155; d += 0.9) { place(d); MatchMemory.turretDegrees = d; try { MatchMemory.class.getField("turretSeenMillis").setLong(null, System.currentTimeMillis()); } catch (Exception e) { } MatchMemory.savedAtMillis = System.currentTimeMillis(); p.world.advance(0.3); m = new Match(p); After.Aim t = new After.Aim(); m.init(t, 1, null); t.target = d; m.start(); m.run(0.3, null); n++; if (t.robot.turret.isBroken()) { bad++; at += f(" %.1f(%s)", d, t.robot.turret.getProblem().substring(0, 45)); } m.stop(); }
                System.out.println(f("seed %d wire low %.3f: stood still, off after START in %d of %d places: %s", seed, g.low, bad, n, at)); continue; }
            powerOff(); place(-4 + 8 * r.nextDouble()); saveFile(0); if (!on("noauto")) auto(); else { p.place(-30, -40, 90 * r.nextInt(4)); MatchMemory.turretDegrees = g.turret(); try { MatchMemory.class.getField("turretSeenMillis").setLong(null, System.currentTimeMillis()); } catch (Exception e) { } MatchMemory.savedAtMillis = System.currentTimeMillis(); MatchMemory.poseGood = true; MatchMemory.pose = Pose.degrees(p.chassis.x, p.chassis.y, Math.toDegrees(p.chassis.h)); MatchMemory.alliance = red ? Alliance.RED : Alliance.BLUE; p.pinpoint.knowsWhereWeAre(); p.setAlliance(red); } p.world.advance(4); tele("TeleOp", num("tele", 60));
            if (on("restart")) for (int i = 0; i < num("again", 6); i++) { p.world.advance(1); if (on("backwards")) g.mirror = !g.mirror; tele("TeleOp again", 4 + 6 * r.nextDouble()); }
            if (on("next")) { later(); if (on("front")) { place(-10 + 20 * r.nextDouble()); } auto2("Next match Auto"); p.world.advance(4); tele("Next match TeleOp", 20); powerOff(); if (on("front")) place(-10 + 20 * r.nextDouble()); auto2("After power off Auto"); p.world.advance(4); tele("After power off TeleOp", 20); }
            if (on("each")) System.out.println(f("seed %d went %.0f to %.0f, own ends %.0f %.0f", seed, g.farRight, g.farLeft, Settings.Turret.SERVO_RIGHT_END, Settings.Turret.SERVO_LEFT_END));
        }
        if (on("ends")) System.out.println(ends); for (String k : count.keySet()) System.out.println(count.get(k) + " x " + k + (eg.get(k).isEmpty() ? "" : "   e.g. " + eg.get(k)));
    }
    static void auto2(String n) { auto(); }
    static void saveFile(double d) throws Exception { SmallFile.save("turret-angle.txt", d); Thread.sleep(100); }
}
