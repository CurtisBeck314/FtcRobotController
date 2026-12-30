package tests;
import bench.*;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.*;
import org.firstinspires.ftc.teamcode.checks.TurretTune;
import java.util.*;
import java.util.function.*;

/** After Turret Tune: aims with the saved numbers through Robot and Turret, and breaks things. */
public class After {
    static final class Aim extends OpMode {
        Robot robot; double target; double rate; boolean ask = true;
        public void init() { robot = new Robot(hardwareMap, "TeleOp"); }
        public void init_loop() { robot.initTask(gamepad1, telemetry); }
        public void loop() { robot.look(); if (ask) robot.turret.setTarget(Math.toRadians(target), Math.toRadians(rate)); robot.turret.act(); telemetry.addLine("PROBLEM " + robot.turret.getProblem()); telemetry.update(); }
        public void stop() { robot.stop(); }
    }
    static String f(String s, Object... a) { return String.format(Locale.US, s, a); }
    static Aim op; static Random r;
    static boolean tune(int seed) { Match.thinking = 0.0008; Tune.robot(seed); Tune.byHand(); Tune.go(400); boolean ok = Tune.m.says("GOOD. The turret is tuned"); Tune.m.stop(); return ok; }
    static void place(double turret, double memory) { Tune.g.setTurret(turret); Tune.g.jammed = false; Tune.g.wires = true; Tune.g.frozen[0] = Tune.g.frozen[1] = Double.NaN; Tune.g.hand = 0; MatchMemory.turretDegrees = memory; MatchMemory.turretSeenMillis = System.currentTimeMillis() - (System.getProperty("old") != null ? 120000L : 0L); Tune.p.broken.clear(); }
    static void begin() { Tune.m = new Match(Tune.p); Tune.m.init(op = new Aim(), 0.8, null); }
    static void go(double seconds, double target) { op.target = target; double end = Tune.p.world.t + seconds; while (Tune.p.world.t < end) { Tune.m.thinking = r.nextInt(150) == 0 ? 0.1 : 0.003 + 0.045 * r.nextDouble() * r.nextDouble(); Tune.m.run(0.001, null); } }
    static double angle() { return Math.toDegrees(op.robot.turret.getAngle()); }
    /** How far past the real cable, which is where the hand stopped. */
    static double past() { return Math.max(Tune.g.farLeft - Tune.leftEnd, Tune.rightEnd - Tune.g.farRight); }
    static void far0() { Tune.g.farLeft = -999; Tune.g.farRight = 999; }

    public static void main(String[] a) throws Exception {
        Measured.file = TempFolder.measured(); Broken.rememberSettings(); String what = a[0]; int from = Integer.parseInt(a[1]), to = Integer.parseInt(a[2]);
        for (int seed = from; seed < to; seed++) { r = new Random(seed * 77 + 5); if (!tune(seed)) { System.out.println("seed " + seed + " not tuned"); continue; }
            double L = Settings.Turret.SERVO_LEFT_END, R = Settings.Turret.SERVO_RIGHT_END;
            FakeTurretGears g = Tune.g; PretendRobot p = Tune.p;
            if (what.equals("hand")) {      // {where the last program left it, where a hand put it, target}
                double[][] all = {{L, 0, 20}, {L, -5, 60}, {L - 3, 0, 90}, {0, Tune.leftEnd - 1, 100}, {-2, 165, 60}, {-10, 160, 60}, {-15, 0, 60}, {90, 0, 60}};
                for (double[] c : all) { place(c[1], c[0]); begin(); double thinks = angle(); boolean can = op.robot.turret.canTurn(); String said = String.join(" / ", Tune.m.screen); Tune.m.start(); far0(); go(3, c[2]);
                    System.out.println(f("seed %d: last program %.0f, hand put it at %.0f, target %.0f: thinks %.0f, turns %s. Went %.0f to %.0f. PAST THE CABLE BY %.0f. [%s]", seed, c[0], c[1], c[2], thinks, can, g.farRight, g.farLeft, past(), seed == from ? said.substring(0, Math.min(170, said.length())) : "")); Tune.m.stop(); }
            }
            if (what.equals("holdA")) {     // the screen says 180, the driver holds A like the notes say
                place(0, L); Tune.m = new Match(p); Tune.m.init(op = new Aim(), 0.8, null); double before = angle(); String s1 = String.join(" / ", Tune.m.screen); Tune.m.pad1.a = true; for (int i = 0; i < 80; i++) Tune.m.initStep(); Tune.m.pad1.a = false; for (int i = 0; i < 5; i++) Tune.m.initStep(); double after = angle(); Tune.m.start(); far0(); go(3, 20);
                System.out.println(f("seed %d: front, screen says %.0f, held A 1.6 s: says %.0f, target 20: went %.0f to %.0f, PAST BY %.0f  %s", seed, before, after, g.farRight, g.farLeft, past(), seed == from ? s1 : "")); Tune.m.stop();
            }
            if (what.equals("change")) {    // a servo that changed. Many jumps
                double top = g.top, deaf = g.deaf, drag = g.drag, sticky = g.sticky;
                String[] names = {"same", "20% faster", "20% slower", "30 ms later", "more rubbing", "faster+later", "slower+later+rubbing"};
                for (int k = 0; k < names.length; k++) { g.top = top; g.deaf = deaf; g.drag = drag; g.sticky = sticky;
                    if (names[k].contains("faster")) g.top *= 1.2; if (names[k].contains("slower")) g.top *= 0.8; if (names[k].contains("later")) g.deaf += 0.03; if (names[k].contains("rubbing")) { g.drag += 0.03; g.sticky += 0.04; }
                    place(0, 0); begin(); Tune.m.start(); far0(); double worst = -99; int bad = 0; String why = "";
                    for (int i = 0; i < 60; i++) { double t = new double[]{L, R, 170, -90, -180 + 360 * r.nextDouble()}[r.nextInt(5)]; go(r.nextBoolean() ? 0.1 + 0.5 * r.nextDouble() : 1.8, t); if (!op.robot.turret.canTurn()) { bad++; if (why.isEmpty()) why = op.robot.turret.getProblem(); } }
                    System.out.println(f("seed %d %s: %.0f to %.0f (own ends %.0f %.0f), closest to cable %.0f degrees, off in %d of 60, pull %.1f late %.3f  %s", seed, names[k], g.farRight, g.farLeft, R, L, -past(), bad, Settings.Turret.SERVO_PULL, Settings.Turret.SERVO_LATE_SECONDS, why)); Tune.m.stop(); }
                g.top = top; g.deaf = deaf; g.drag = drag; g.sticky = sticky;
            }
            if (what.equals("quiet")) {     // which hub, how long, when. from one end to the other
                double faster = a.length > 3 ? Double.parseDouble(a[3]) : 1; g.top *= faster;
                for (String hub : new String[]{"wire"}) for (double q : new double[]{0.6, 0.7, 0.8, 1.0}) { int rip = 0, half = 0, n = 0; double worst = -99; String first = "";
                    for (int i = 0; i < 24; i++) { boolean left = i % 2 == 0; double start = left ? R : L, end = left ? L : R; if (i % 4 > 1) start = left ? -30 : 70; place(start, start); begin(); Tune.m.start(); go(0.3, start); far0(); double when = 0.9 * r.nextDouble(); if (when > 0.02) go(when, end); else op.target = end; double at = g.turret(), sp = -g.speed / 2;
                        if (!hub.equals("servo")) p.hub.silence(q); if (!hub.equals("wire")) p.hub2.silence(q); go(q + 0.3, end); double afterwards = past(), real = g.turret(), thinks = angle(); boolean lie = op.robot.turret.canTurn() && Math.abs(thinks - real) > 60; if (lie) System.out.println(f("   LIE: quiet %.1f, %.2f s after a jump %.0f to %.0f, at %.0f turning %.0f, power %.2f. After it really %.0f, thinks %.0f and is sure", q, when, start, end, at, sp, p.spinners[1].power, real, thinks)); go(3, end); n++; boolean off = Math.abs(angle() - g.turret()) > 60; if (off) half++; if (past() > 0) { rip++; if (first.isEmpty()) first = f("e.g. %.2f s after a jump %.0f to %.0f, at %.0f turning %.0f: past by %.0f, %.0f right after the silence, thinks %.0f really %.0f", when, start, end, at, sp, past(), afterwards, angle(), g.turret()); } worst = Math.max(worst, past()); Tune.m.stop(); }
                    System.out.println(f("seed %d, %s hub quiet %.1f s: past the cable %d of %d, worst %.0f, half a turn wrong %d  %s", seed, hub, q, rip, n, worst, half, first)); }
            }
            if (what.equals("order")) {     // silence right in the loop after a jump
                for (double q : new double[]{0.75, 0.8}) { int rip = 0, half = 0, n = 0; String first = "";
                    for (int i = 0; i < 12; i++) { place(R, R); begin(); Tune.m.start(); go(0.4, R); far0(); op.target = L; Tune.m.thinking = 0.01; Tune.m.run(0.001, null); double sent = p.spinners[1].power; p.hub.silence(q + 0.01 * r.nextDouble()); p.hub2.silence(q + 0.01 * r.nextDouble()); go(q + 0.3, L); double then = g.turret(), thinks = angle(); boolean can = op.robot.turret.canTurn(); go(3, L); n++; if (Math.abs(thinks - then) > 60 && can) half++; if (past() > 0) { rip++; if (first.isEmpty()) first = f("power %.2f sent, after the silence really %.0f, thinks %.0f, sure %s, ended at %.0f, PAST BY %.0f", sent, then, thinks, can, g.turret(), past()); } Tune.m.stop(); }
                    System.out.println(f("seed %d, both hubs quiet %.2f s from the loop after a jump: past the cable %d of %d, half a turn wrong and sure %d  %s", seed, q, rip, n, half, first)); }
            }
            if (what.equals("drift")) {     // the wire sticks while the turret stands on its target. Then the target moves a few degrees
                for (double step : new double[]{4, 6, 8, 12, -6, -10}) { place(40, 40); begin(); Tune.m.start(); go(1.5, 40); g.frozen[0] = p.hub.analog[0]; far0(); go(8, 40 + step); System.out.println(f("seed %d, stuck wire, target moves %.0f: really went %.0f to %.0f in 8 s, PAST BY %.0f, thinks %.0f, turning %s", seed, step, g.farRight, g.farLeft, past(), angle(), op.robot.turret.canTurn())); Tune.m.stop(); }
            }
            if (what.equals("nearend")) {   // nothing is broken. It stands close to an end and has to go to the end
                int bad = 0, n = 0; String first = ""; for (double off : new double[]{4, 8, 12, 16, 20, 25, 30, 40, 60}) for (int side = 0; side < 2; side++) for (int k = 0; k < 3; k++) { double end = side == 0 ? L : R, st = side == 0 ? L - off : R + off; place(st, st); begin(); Tune.m.start(); go(0.6, st); far0(); go(2, end); n++; if (!op.robot.turret.canTurn()) { bad++; if (first.isEmpty()) first = f("e.g. from %.0f to %.0f: stopped at %.0f. ", st, end, g.turret()) + op.robot.turret.getProblem(); } Tune.m.stop(); }
                System.out.println(f("seed %d, healthy turret, short move to its end: switched itself off %d of %d  %s", seed, bad, n, first));
            }
            if (what.equals("stick")) {
                int rip = 0, n = 0; double worst = -99; String first = ""; double w2 = -99; int rip2 = 0; String first2 = "";
                for (int i = 0; i < 80; i++) { boolean left = i % 2 == 0; double start = left ? R : L, end = left ? L : R; if (i % 4 > 1) start = left ? 60 : 20; place(start, start); begin(); Tune.m.start(); go(0.3, start); far0(); double when = 0.05 + 1.0 * r.nextDouble(); go(when, end); double at = g.turret(), sp = -g.speed / 2; g.frozen[0] = p.hub.analog[0]; go(3, end); n++; double p1 = past(); if (p1 > 0) { rip++; if (first.isEmpty()) first = f("stuck at %.0f turning %.0f to %.0f: past by %.0f. %s", at, sp, end, p1, op.robot.turret.getProblem()); } worst = Math.max(worst, p1); Tune.m.stop();
                    begin(); Tune.m.start(); go(3, end); if (past() > 0 && p1 <= 0) { rip2++; if (first2.isEmpty()) first2 = f("stuck at %.0f to %.0f: past by %.0f after a second program", at, end, past()); } w2 = Math.max(w2, past()); Tune.m.stop(); }
                System.out.println(f("seed %d, wire sticks while turning: past the cable %d of %d, worst %.0f %s. And in the next program %d more, worst %.0f %s", seed, rip, n, worst, first, rip2, w2, first2));
            }
            if (what.equals("leftover")) {  // tuned, then the gear got lifted off and turned, then Part 1 again, then circle during Part 2
                for (double stopAt : new double[]{3, 8, 20, 60, 95}) { if (!tune(seed)) continue; g = Tune.g; p = Tune.p; g.start = (g.start + (g.falls ? 270 : 90) * (System.getProperty("flip") != null ? 3 : 1)) % 360; Match.thinking = 0.0008; p.betweenPrograms(); Tune.m = new Match(p); 
                    Tune.byHand(); Tune.triangle(); Tune.m.runUntil(stopAt, () -> false); Tune.m.pad1.b = true; Tune.rest(0.1); Tune.m.pad1.b = false; Tune.rest(3); boolean stopped = Tune.m.says("STOPPED"); Tune.hand(0, false); Tune.m.stop(); String said = String.join(" / ", Tune.m.screen);
                    Tune.p.broken.clear(); begin(); boolean can = !op.robot.turret.isMissing() && op.robot.turret.canTurn(); double thinks = angle(); Tune.m.start(); far0(); go(3, Settings.Turret.SERVO_RIGHT_END); double a1 = past(); go(3, Settings.Turret.SERVO_LEFT_END);
                    System.out.println(f("seed %d, gear moved, circle at %.0f s (stopped %s): CHECKED %s, really at the front, thinks %.0f, turns %s, went %.0f to %.0f, PAST BY %.0f", seed, stopAt, stopped, Settings.Turret.SERVOS_CHECKED, thinks, can, g.farRight, g.farLeft, past())); Tune.m.stop(); }
            }
        }
    }
}
