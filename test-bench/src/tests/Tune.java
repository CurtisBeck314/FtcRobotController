package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.checks.TurretTune;
import org.firstinspires.ftc.teamcode.robot.*;
import org.firstinspires.ftc.teamcode.shared.*;
import java.util.*;

/** Runs "Turret Tune" on many pretend turrets, each one a bit different, and then breaks things in the middle of it. */
public class Tune {
    static int passed, failed; static PretendRobot p; static Match m; static FakeTurretGears g; static Random dice; static double leftEnd, rightEnd, thumb;
    static void check(String what, boolean ok, String more) { if (ok) passed++; else failed++; System.out.println((ok ? "PASS  " : "FAIL  ") + what + (more.isEmpty() ? "" : "   (" + more + ")")); }
    static String f(String s, Object... a) { return String.format(Locale.US, s, a); }
    static String screen() { return String.join(" / ", m.screen); }
    static double between(double a, double b) { return a + (b - a) * dice.nextDouble(); }

    static void robot(int seed) {
        Measured.file = TempFolder.measured(); Measured.forgetAll(); Broken.reset(); dice = new Random(seed); PretendRobot.layout = 1;
        p = new PretendRobot(seed); m = new Match(p); g = p.gears; g.only = 1; p.unconfigure("nothing");
        leftEnd = seed == 0 ? 176 : between(150, 179); rightEnd = seed == 0 ? -88 : -between(78, 89.5); thumb = seed == 0 ? 0.15 : between(0.05, 0.25);
        if (System.getProperty("ours") != null) {       // the real turret's numbers, from laptop/look_at_turret.py: drag,sticky,deaf,lag,top,topPower. Every seed then only changes them a little
            String[] x = System.getProperty("ours").split(","); double[] v = new double[6]; for (int i = 0; i < 6; i++) v[i] = Double.parseDouble(x[i].trim()) * (seed == 0 ? 1 : between(0.93, 1.07));
            g.mirror = dice.nextBoolean(); g.falls = dice.nextBoolean(); g.start = between(0, 360); g.drag = v[0]; g.sticky = Math.max(v[1], v[0] + 0.002); g.deaf = v[2]; g.lag = v[3]; g.top = v[4]; g.topPower = v[5]; return;
        }
        if (seed == 0) return;
        g.mirror = dice.nextBoolean(); g.falls = dice.nextBoolean(); g.start = between(0, 360); g.low = between(0, 0.1); g.high = between(3.15, 3.3);
        g.drag = between(0.02, 0.09); g.sticky = g.drag + between(0.01, 0.06); g.deaf = between(0.06, 0.11); g.lag = between(0.01, 0.035); g.top = between(400, 600); g.topPower = between(0.3, 0.6);
    }
    static void rest(double s) { m.run(s, null); }
    static void press(java.util.function.Consumer<Boolean> b) { b.accept(true); rest(0.1); b.accept(false); rest(0.1); }
    static void cross() { press(b -> m.pad1.a = b); }
    static void triangle() { press(b -> m.pad1.y = b); }
    /** A hand turns it there, faster and slower, and the thumb presses cross a bit late when it passes the front. */
    static void hand(double to, boolean marks) {
        double way = Math.signum(to - g.turret()), speed = between(60, 160); boolean[] passed = {false}; double[] pressAt = {9e9};
        double longest = p.world.t + 15;
        while ((to - g.turret()) * way > 1 && p.world.t < longest) {
            double left = Math.abs(to - g.turret()); double v = Math.min(speed * (0.75 + 0.25 * Math.sin(p.world.t * 3)), 6 * left + 6); g.hand = -2 * way * v;
            if (!passed[0] && g.turret() * way > 0 && marks) { passed[0] = true; pressAt[0] = p.world.t + thumb; }
            m.pad1.a = p.world.t > pressAt[0] && p.world.t < pressAt[0] + 0.12; rest(0.02);
        }
        g.hand = 0; m.pad1.a = false; rest(0.35);
    }
    static void byHand() {
        m.init(new TurretTune(), 1.2, null); m.start(); rest(0.3);
        hand(leftEnd, false); hand(rightEnd, true); hand(leftEnd, true); hand(rightEnd, true); hand(leftEnd, true); hand(rightEnd * 0.98, true); hand(between(-0.8, 0.8), false); rest(0.4); cross();
    }
    static double[] go(double longest) { double from = p.world.t; g.farLeft = 0; g.farRight = 0; triangle(); m.runUntil(longest, () -> m.says("NEXT")); return new double[]{p.world.t - from}; }
    static boolean limp() { return !p.spinners[1].isPwmEnabled(); }

    static boolean cableFine() { return !String.join(" ", p.broken).contains("cable") && g.farLeft < leftEnd + 1 && g.farRight > rightEnd - 1; }
    static String ends() { return f("%.0f to %.0f, the ends are %.0f and %.0f. ", g.farRight, g.farLeft, rightEnd, leftEnd); }
    static boolean want(String only, String name) { return only.isEmpty() || name.contains(only); }

    /** Things that go wrong, each one at some moment in Part 2. */
    static void trouble(int seed, String only) {
        for (String what : new String[]{"the wire falls out", "the wire sticks", "the hub is quiet", "it jams", "circle", "STOP"}) {
            if (!want(only, what)) continue;
            robot(seed); byHand(); String n = "Turret " + seed + ", " + what + ": "; double when = between(1, 95), quiet = between(0.05, 0.6);
            double t0 = p.world.t; g.farLeft = g.farRight = 0; triangle(); boolean[] did = {false}; double[] at = {0}, stopped = {-1};
            m.runUntil(when, () -> false); boolean running = m.says("STAY BACK") || m.says("STAND BACK"); double angle = g.turret(), speed = g.speed / 2;
            if (what.contains("falls")) g.wires = false; else if (what.contains("sticks")) g.frozen[0] = p.hub.analog[0]; else if (what.contains("quiet")) p.hub.silence(quiet); else if (what.contains("jams")) g.jammed = true;
            else if (what.equals("circle")) m.pad1.b = true;
            if (what.equals("STOP")) { m.stop(); check(n + "limp at once", limp(), f("at %.1f s", when)); p.world.advance(1); check(n + "the cable is fine", cableFine(), ends()); continue; }
            rest(0.02); boolean zero = p.spinners[1].power == 0 || limp(); m.pad1.b = false;
            m.runUntil(what.contains("quiet") ? 200 : 25, () -> m.says("NEXT")); rest(2.5);
            String where = f("at %.1f s, at %.0f degrees, turning %.0f, ", when, angle, speed);
            if (what.contains("quiet")) check(n + "it stops or carries on, and the cable is fine", cableFine() && m.says("NEXT"), where + f("quiet for %.2f s, ", quiet) + ends() + screen());
            else {
                check(n + "it stops", (m.says("STOPPED") || what.contains("jams") && m.says("NOT GOOD")) && (p.spinners[1].power == 0 || limp()), where + ends() + screen()); check(n + "the cable is fine", cableFine(), where + ends());
            }
            if (what.equals("circle")) { check(n + "power 0 right away", zero, where); check(n + "a hand can turn it again", limp(), ""); hand(0, false); go(300); check(n + "then triangle does all of Part 2", m.says("GOOD. The turret is tuned"), screen()); }
            m.stop();
        }
        if (want(only, "hands")) {
            robot(seed); byHand(); triangle(); rest(1.5); g.hand = 40; rest(1.5); g.hand = 0; rest(0.3); boolean said = m.says("Somebody is still turning it"); rest(8); check("Turret " + seed + ", hands still on it: no start", said && Math.abs(p.spinners[1].power) < 1e-9 | limp(), screen()); hand(0, false); go(300); check("Turret " + seed + ", hands: then it works", m.says("GOOD. The turret is tuned"), screen()); m.stop();
        }
        if (want(only, "creep")) {
            robot(seed); byHand(); g.creep = (seed % 2 == 0 ? 1 : -1) * (g.sticky + 0.03); g.farLeft = g.farRight = 0; triangle(); m.runUntil(20, () -> m.says("STOPPED")); rest(0.5); check("Turret " + seed + ", it creeps at power 0: it says so and stops", (m.says("still turning it") || m.says("turns by itself at power 0")) && cableFine(), ends() + screen()); rest(3); check("Turret " + seed + ", creep: no signal after that", limp(), ""); m.stop();
        }
        if (want(only, "one spot")) {
            robot(seed); byHand(); p.spinners[1].oneSpot = true; g.spot = between(-150, 150); g.farLeft = g.farRight = 0; triangle(); m.runUntil(20, () -> m.says("STOPPED")); rest(3); check("Turret " + seed + ", it goes to one spot: it stops", m.says("STOPPED") && limp() && cableFine(), ends() + screen()); m.stop();
        }
        if (want(only, "missing")) {
            robot(seed); m.init(new TurretTune(), 1.2, null); m.start(); rest(0.3); triangle(); check("Turret " + seed + ", missing: nothing done yet, so triangle does nothing", limp() && m.says("twice"), screen()); hand(leftEnd, false); hand(rightEnd, true); triangle(); check("Turret " + seed + ", missing: one time isn't enough", limp() && m.says("twice"), screen());
            hand(leftEnd, true); hand(rightEnd, true); hand(0, false); triangle(); check("Turret " + seed + ", missing: straight held still", limp() && m.says("hold it still"), screen()); cross(); hand(100, false); triangle(); check("Turret " + seed + ", missing: has to point to the front", limp() && m.says("Point it to the front first"), screen()); hand(3, false); go(300); check("Turret " + seed + ", missing: then it works", m.says("GOOD. The turret is tuned") && Math.abs(g.turret()) < 2.5, screen()); m.stop();
        }
        if (want(only, "wrong front")) {
            robot(seed); byHand(); double off = (seed % 2 == 0 ? 1 : -1) * between(14, 30); hand(off, false); cross(); boolean told = m.says("degrees away from where you held it still"); g.farLeft = g.farRight = 0; triangle(); m.runUntil(300, () -> m.says("NEXT")); check("Turret " + seed + ", wrong front: it says the two don't agree, and the cable is fine", told && cableFine(), f("%.0f off, ", off) + ends() + screen()); m.stop();
        }
        if (want(only, "hurry")) {      // people who skip something in Part 1. It has to ask, and never start with a wrong front
            for (String what : new String[]{"stops at straight each time", "never pressed while turning", "never went to the right end", "the last cross was 20 degrees off", "the last cross was a quarter turn off"}) {
                robot(seed); m.init(new TurretTune(), 1.2, null); m.start(); rest(0.3); double off = what.contains("20 degrees") ? 20 : what.contains("quarter") ? 90 : 0; boolean stops = what.startsWith("stops");
                for (int i = 0; i < 2; i++) for (double end : new double[]{leftEnd, what.contains("right end") ? -10 : rightEnd}) { hand(end, !stops && !what.startsWith("never pressed")); if (stops) { hand(between(-1, 1), false); rest(0.4); cross(); } }
                hand(off + between(-1, 1), false); rest(0.4); cross(); String said = screen(); double at = g.turret(); go(stops ? 300 : 20);
                if (stops) check("Turret " + seed + ", hurry, " + what + ": that works too", m.says("GOOD. The turret is tuned"), said + " THEN " + screen());
                else check("Turret " + seed + ", hurry, " + what + ": it asks, and doesn't move", limp() && Math.abs(g.turret() - at) < 1 && (what.contains("right end") && m.says("right end yet") || m.says(what.contains("right end") ? "past straight both ways" : what.startsWith("never") ? "past straight both ways" : "two different places")), said);
                m.stop();
            }
        }
        if (want(only, "plug")) {
            robot(seed); byHand(); triangle(); m.runUntil(between(6, 40), () -> m.says("NEXT")); g.wires = false; m.runUntil(30, () -> m.says("NEXT")); rest(2); hand(leftEnd - 20, false); g.wires = true; rest(1.5); double at = g.turret(); go(20);
            check("Turret " + seed + ", the plug falls out in Part 2, and goes back in with the turret far left: start over", limp() && Math.abs(g.turret() - at) < 1 && m.says("twice"), screen()); m.stop();
        }
        if (want(only, "low plug")) for (double low : new double[]{0.12, 0.4, 0.66, 0.84}) {     // the plug falls out while the wire is close to 0 anyway, so there's no big jump
            robot(seed); m.init(new TurretTune(), 1.2, null); m.start(); rest(0.3); hand(leftEnd, false); double go = leftEnd; while (go > rightEnd && Math.abs(p.hub.analog[0] - low) > 0.06) { go -= 1; hand(go, false); }
            if (Math.abs(p.hub.analog[0] - low) > 0.06) { m.stop(); continue; } double was = p.hub.analog[0]; g.wires = false; rest(1); boolean says = m.says("The position wire says nothing. Check its plug."); hand(0, false); triangle(); rest(4); boolean still = limp() && m.says("The position wire says nothing"); g.wires = true; rest(1); String after = screen();
            for (int i = 0; i < 2; i++) { hand(leftEnd, true); hand(rightEnd, true); } hand(leftEnd, true); hand(rightEnd * 0.98, true); hand(between(-0.8, 0.8), false); rest(0.4); cross(); boolean quiet = !m.says("says nothing") && !m.says("twice"); go(300);
            check("Turret " + seed + f(", low plug, it falls out at %.2f volts: it says so, and then it works", was), says && still && quiet && m.says("GOOD. The turret is tuned") && cableFine(), "says it " + says + ", still " + still + ", quiet after that " + quiet + ". AFTER THE PLUG: " + after + " THEN " + screen()); m.stop();
        }
        if (want(only, "more taps")) {      // cross while it turns, then held still, and then a few more while it turns, which is what somebody careful does
            robot(seed); m.init(new TurretTune(), 1.2, null); m.start(); rest(0.3); triangle(); hand(leftEnd, false); hand(rightEnd, true); hand(leftEnd, true); hand(0, false); rest(0.4); cross(); hand(rightEnd, false); hand(leftEnd, true); hand(rightEnd, true); hand(leftEnd, true); hand(rightEnd * 0.5, true); hand(between(-0.8, 0.8), false); rest(0.4); cross();
            boolean clean = !m.says("twice"); String said = screen(); go(300); check("Turret " + seed + ", more taps after the first held one: it still starts, and an old message is gone", clean && m.says("GOOD. The turret is tuned"), said + " THEN " + screen()); m.stop();
        }
        if (want(only, "old numbers")) {     // it was tuned before, and somebody fixed the aim by hand after that
            robot(seed); g.setItUp(); Measured.set("Turret.SERVOS_CHECKED", true); Measured.set("Turret.TRIM_DEGREES", -7); m.init(new TurretTune(), 1.2, null); m.start(); rest(0.3); boolean calm = !m.says("IS GONE"); hand(leftEnd, false); hand(rightEnd, true); boolean warns = m.says("THE OLD \"GOOD\" IS GONE") && !Settings.Turret.SERVOS_CHECKED;
            hand(leftEnd, true); hand(rightEnd, true); hand(leftEnd, true); hand(rightEnd * 0.98, true); hand(between(-0.8, 0.8), false); rest(0.4); cross(); go(300);
            check("Turret " + seed + ", old numbers: it says that GOOD is gone, and the old aim fix is gone too", calm && warns && m.says("GOOD. The turret is tuned") && !m.says("IS GONE") && m.says("The old aim fix (-7 degrees) is gone") && Settings.Turret.TRIM_DEGREES == 0 && Settings.Turret.SERVOS_CHECKED, "calm " + calm + ", warns " + warns + ". " + screen()); m.stop();
        }
        if (want(only, "stop it")) for (String how : new String[]{"circle with OPTIONS held", "circle on gamepad 2"}) {
            robot(seed); byHand(); triangle(); m.runUntil(between(0.5, 60), () -> false); m.pad1.start = how.contains("OPTIONS"); rest(0.05); (m.pad1.start ? m.pad1 : m.pad2).b = true; rest(0.25); boolean now = m.says("STOPPED") && Math.abs(p.spinners[1].power) < 0.01; m.pad1.b = m.pad1.start = m.pad2.b = false;
            check("Turret " + seed + ", stop it, " + how, now, screen()); m.stop();
        }
        if (want(only, "too far")) {
            robot(seed); leftEnd = 196; rightEnd = -104; byHand(); go(300); check("Turret " + seed + ", the hand went too far: it still stays where the cable is fine", m.says("GOOD") && g.farLeft < 172 && g.farRight > -87, ends() + screen()); m.stop();
        }
        if (want(only, "no wire")) {
            robot(seed); g.wires = false; m.init(new TurretTune(), 1.2, null); boolean said = m.says("SAYS 0"); m.start(); rest(1); triangle(); rest(6); check("Turret " + seed + ", no wire: it says so and never gets a signal", said && limp() && m.says("HASN'T CHANGED"), screen()); m.stop();
        }
    }

    public static void main(String[] args) throws Exception { Measured.file = TempFolder.measured(); Broken.rememberSettings();
        if (args.length > 1 && args[0].equals("trouble")) { trouble(Integer.parseInt(args[1]), ""); System.out.println(passed + " passed, " + failed + " failed"); return; }
        int from = args.length > 0 ? Integer.parseInt(args[0]) : 0, to = args.length > 1 ? Integer.parseInt(args[1]) : 40; String only = args.length > 2 ? args[2] : "";
        double worst60 = 0; int good = 0, all = 0;
        if (only.isEmpty()) for (int seed = from; seed < to; seed++) {
            robot(seed); byHand(); String n = "Turret " + seed + ": ";
            boolean ready = m.says("Then press TRIANGLE"); if (!ready) { check(n + "ready after Part 1", false, screen()); m.stop(); continue; }
            boolean one = p.spinners[0].isPwmEnabled(); double took = go(400)[0]; boolean ok = m.says("GOOD. The turret is tuned"); all++; if (ok) good++;
            check(n + "tunes itself", ok && Settings.Turret.SERVOS_CHECKED, f("%.0f s, really drag %.3f sticky %.3f late %.3f, top %.0f at %.2f. Saved least %.3f late %.3f full %.0f brakes %.0f pull %.1f most %.2f. ", took, g.drag, g.sticky, g.deaf + g.lag, g.top / 2, g.topPower,
                Settings.Turret.SERVO_LEAST_POWER, Settings.Turret.SERVO_LATE_SECONDS, Settings.Turret.SERVO_TOP_SPEED, Settings.Turret.SERVO_BRAKING, Settings.Turret.SERVO_PULL, Settings.Turret.SERVO_MOST_POWER) + screen());
            check(n + "stays away from the ends of the cable", g.farLeft < leftEnd - 3 && g.farRight > rightEnd + 3 && p.broken.isEmpty(), f("%.0f to %.0f, the ends are %.0f and %.0f ", g.farRight, g.farLeft, rightEnd, leftEnd) + p.broken);
            check(n + "ends at the front, and Turret1 never got a signal", Math.abs(g.turret()) < 2.5 && !one && !p.spinners[0].isPwmEnabled(), f("%.1f", g.turret())); m.stop();
            check(n + "limp after STOP", limp(), "");
            // And then a match. TeleOp aims with these numbers
            p.betweenPrograms(); p.setAlliance(true); p.place(-45, -25, 40); p.pinpoint.knowsWhereWeAre(); p.onBoard = 4; p.weight = -1000; MatchMemory.savedAtMillis = System.currentTimeMillis(); MatchMemory.alliance = Alliance.RED;
            MatchMemory.pose = Pose.degrees(-45, -25, 40); MatchMemory.poseGood = true; MatchMemory.ballsOnBoard = 4; MatchMemory.hiveUp = HiveSide.AUDIENCE; MatchMemory.hiveWeight = -1000; Settings.Position.CHECKED = true;
            m = new Match(p); g.farLeft = g.farRight = 0; m.init(new org.firstinspires.ftc.teamcode.opmodes.MainTeleOp(), 0.7, null); boolean quiet = !m.says("spinning servo") && !m.says("position wire"); m.start(); rest(0.2);
            m.pad1.a = true; rest(0.1); m.pad1.a = false; rest(6); check(n + "then TeleOp aims with it and shoots four", p.shot == 4 && p.hits >= 3 && (g.farLeft > 5 || g.farRight < -5) && p.broken.isEmpty() && quiet && !p.spinners[0].isPwmEnabled(),
                f("%d shot, %d in, turret %.0f to %.0f %s ", p.shot, p.hits, g.farRight, g.farLeft, p.broken) + screen()); m.stop();
        }
        if (!only.isEmpty()) for (int seed = from; seed < to; seed++) trouble(seed, only);
        System.out.println(f("%d of %d tuned", good, all));
        System.out.println(passed + " passed, " + failed + " failed");
    }
}
