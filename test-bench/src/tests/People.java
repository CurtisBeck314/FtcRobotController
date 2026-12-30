package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.checks.TurretTune;
import org.firstinspires.ftc.teamcode.robot.*;
import org.firstinspires.ftc.teamcode.shared.*;
import java.util.*;
import static tests.Tune.*;

/** People who do something else than planned, in Part 1 and around it. */
public class People {
    static double quietAt = 1e9, quietFor; static int rips, all, wrongEnds;
    static boolean ripped() { return String.join(" ", p.broken).contains("cable"); }
    static void newRobot(int seed) { robot(seed); quietAt = 1e9; }
    /** The chain stops the hand at the ends. */
    static void stops() { final FakeTurretGears gg = g; final PretendRobot pp = p; p.world.things.add(dt -> { if (gg.hand != 0) { if (gg.turret() > leftEnd + 2 && gg.hand < 0 || gg.turret() < rightEnd - 1.5 && gg.hand > 0) { gg.hand = 0; gg.speed = 0; } } if (pp.world.t > quietAt) { quietAt = 1e9; pp.hub.silence(quietFor); } }); }
    static void tuneOn() { m.init(new TurretTune(), 1.2, null); m.start(); rest(0.3); }
    static void sweeps() { hand(leftEnd, false); hand(rightEnd, true); hand(leftEnd, true); hand(rightEnd, true); hand(leftEnd, true); hand(rightEnd * 0.98, true); hand(between(-0.8, 0.8), false); rest(0.4); cross(); }
    static String numbers() { return f("saved: checked %s, front %.2f V, climbsLeft %s (really %s), right %.0f left %.0f", Settings.Turret.SERVOS_CHECKED, Settings.Turret.WIRE_FRONT, Settings.Turret.WIRE_CLIMBS_LEFT, g.falls, Settings.Turret.SERVO_RIGHT_END, Settings.Turret.SERVO_LEFT_END); }
    static void far() { g.farLeft = g.farRight = g.turret(); }
    static String went() { return f("went %.0f to %.0f", g.farRight, g.farLeft); }
    /** TeleOp aims for a while, with the robot turned this way. */
    static void tele(double heading, double seconds) {
        p.betweenPrograms(); p.setAlliance(true); p.place(-45, -25, heading); p.pinpoint.knowsWhereWeAre(); p.onBoard = 4; p.weight = -1000; MatchMemory.savedAtMillis = System.currentTimeMillis(); MatchMemory.alliance = Alliance.RED;
        MatchMemory.pose = Pose.degrees(-45, -25, heading); MatchMemory.poseGood = true; MatchMemory.ballsOnBoard = 4; MatchMemory.hiveUp = HiveSide.AUDIENCE; MatchMemory.hiveWeight = -1000; Settings.Position.CHECKED = true;
        m = new Match(p); far(); m.init(new org.firstinspires.ftc.teamcode.opmodes.MainTeleOp(), 0.9, null); initSaid = screen(); m.start(); rest(0.2); m.pad1.a = true; rest(0.1); m.pad1.a = false; rest(seconds);
    }
    static String initSaid = "";
    static void tally(String what, boolean bad, String more) { all++; if (bad) rips++; if (bad || VERBOSE) System.out.println((bad ? "BAD   " : "ok    ") + what + "  " + more); }
    static final double LOW = Double.parseDouble(System.getProperty("low", "0.3")); static final boolean VERBOSE = Boolean.getBoolean("v");

    public static void main(String[] args) throws Exception {
        Measured.file = TempFolder.measured(); Broken.rememberSettings(); String only = args[0]; int from = Integer.parseInt(args[1]), to = Integer.parseInt(args[2]);
        for (int seed = from; seed < to; seed++) switch (only) {
            case "quiet1": {
                newRobot(seed); stops(); tuneOn(); quietAt = p.world.t + between(0.3, 16); quietFor = between(LOW, 2); double at = quietAt - p.world.t; sweeps(); boolean ready = m.says("Then press TRIANGLE"); String said = screen();
                if (!ready) { cross(); ready = m.says("Then press TRIANGLE"); }
                boolean warned = m.says("degrees away from where");
                if (!ready) { tally("Turret " + seed, false, "not ready: " + said); m.stop(); break; }
                go(300); boolean b = ripped(); String w = went(), n = numbers(); m.stop(); tally("Turret " + seed, b, f("quiet at %.1f s for %.2f s; Part 2 %s; %s; warned %s; before triangle: %s", at, quietFor, w, n, warned, said)); break; }
            case "quiet3": {        // the same with quicker hands (150 to 300 degrees per second), and it gets quiet while they turn it
                newRobot(seed); stops(); tuneOn(); double v = between(150, 300), q = between(0.4, 2); int many = Integer.getInteger("sweeps", 5), which = Integer.getInteger("in", dice.nextInt(many));
                for (int i = 0; i < many; i++) { double to2 = i % 2 == 0 ? leftEnd : rightEnd, w2 = Math.signum(to2 - g.turret()), end = p.world.t + 8; if (i == which) { quietFor = q; quietAt = p.world.t + between(0.05, 0.5); }
                    while ((to2 - g.turret()) * w2 > 1 && p.world.t < end) { g.hand = -2 * w2 * v; rest(0.001); } g.hand = 0; rest(0.5); }
                hand(0, false); rest(0.5); cross();
                // It says "end to end, twice" again, so they do that
                if (!m.says("Then press TRIANGLE")) { for (int i = 0; i < 5; i++) { double to2 = i % 2 == 0 ? leftEnd : rightEnd, w2 = Math.signum(to2 - g.turret()), end = p.world.t + 8; while ((to2 - g.turret()) * w2 > 1 && p.world.t < end) { g.hand = -2 * w2 * v; rest(0.001); } g.hand = 0; rest(0.5); } hand(0, false); rest(0.5); cross(); }
                String said = screen(); boolean ready = m.says("Then press TRIANGLE"); if (!ready) { tally("Turret " + seed, false, "not ready: " + said); m.stop(); break; }
                double[] e = ends(said); if (Math.abs(e[1] - leftEnd) < 25 && Math.abs(e[0] + rightEnd) < 25) { tally("Turret " + seed, false, "right ends"); m.stop(); break; } wrongEnds++;
                p.broken.clear(); far(); go(300); boolean b = ripped(); String w = went(), n = numbers(), s2 = screen(); m.stop(); tally("Turret " + seed, b, f("quiet for %.2f s in sweep %d, hand %.0f fast; before triangle: %s. Part 2 %s; %s; %s", q, which, v, said, w, n, s2)); break; }
            case "triangle2": {     // triangle gets pressed twice, and later somebody stops it with circle
                newRobot(seed); byHand(); triangle(); rest(between(0.1, 6)); triangle(); m.runUntil(between(3, 60), () -> m.says("NEXT")); boolean was = m.says("STAY BACK") || m.says("STAND BACK"); press(x -> m.pad1.b = x); double t = p.world.t; String right = screen();
                double a0 = g.turret(); far(); m.runUntil(12, () -> p.spinners[1].isPwmEnabled() && Math.abs(p.spinners[1].power) > 0.05); boolean again = Math.abs(p.spinners[1].power) > 0.05;
                tally("Turret " + seed, was && again, f("circle, and %.1f s later it runs again by itself. Right after circle the screen said: %s", p.world.t - t, right)); m.stop(); break; }
            case "cross2": {        // cross gets pressed in Part 2, and later somebody stops it with circle
                newRobot(seed); byHand(); double f0 = 0; triangle(); m.runUntil(between(7, 40), () -> false); cross(); m.runUntil(between(3, 30), () -> m.says("NEXT")); press(x -> m.pad1.b = x); rest(2); hand(0, false); String s = screen(); boolean moved = !s.contains("points 0 ") && !s.contains("points 1 ") && !s.contains("points 2 ");
                String after = ""; if (moved) { boolean r = m.says("Then press TRIANGLE"); go(300); after = "ready " + r + ", then: " + screen() + went() + numbers(); }
                tally("Turret " + seed, moved, "at the front the screen says: " + s + after); m.stop(); break; }
            case "old": case "oldgear": {        // it was tuned well once. Then somebody starts Turret Tune again, and STOPs it early. (oldgear: and the gear was lifted off and put back a quarter turn farther, like the TIP says)
                newRobot(seed); byHand(); go(300); if (!m.says("GOOD. The turret is tuned")) { m.stop(); break; } m.stop(); if (only.equals("oldgear")) { g.start += 90; g.step(0); }
                m = new Match(p); byHand(); triangle(); double when = between(1, 95); m.runUntil(when, () -> m.says("NEXT")); double angle = g.turret(); String now = screen(); m.stop(); p.world.advance(0.5); angle = g.turret(); String n = numbers(); double h = between(-180, 180); tele(h, 5);
                tally("Turret " + seed, ripped(), f("STOP after %.0f s of Part 2 with the turret at %.0f. %s. TeleOp %s. INIT said: %s", when, angle, n, went(), initSaid)); m.stop(); break; }
            case "short": {         // the hand stops early on the left
                newRobot(seed); double real = leftEnd; leftEnd = between(50, 72); byHand(); leftEnd = real; String s = screen(); hand(40, false); press(x -> m.pad1.dpad_left = x); String s2 = screen(); hand(0, false); go(300); boolean good = m.says("GOOD. The turret is tuned"); String w = went(), n = numbers(); m.stop(); boolean mirrored = Settings.Turret.WIRE_CLIMBS_LEFT != g.falls;
                double by = between(100, 170); if (good && mirrored) { tuneless(by); } tele(between(-180, 180), 5);
                tally("Turret " + seed, good && mirrored, f("GOOD, but mirrored. Part 2 %s, cable %s; %s; before: %s; after D-pad left at 40 left: %s; then TeleOp from %.0f: ripped %s, %s", w, ripped(), n, s, s2, by, ripped(), went())); m.stop(); break; }
            case "between": {       // TeleOp ends with the turret far left. Somebody turns it to the front. The next TeleOp
                newRobot(seed); byHand(); go(300); if (!m.says("GOOD. The turret is tuned")) { m.stop(); break; } m.stop(); double h = between(-180, 180); tele(h, 5); m.stop(); p.world.advance(1); double was = g.turret(), saved = MatchMemory.turretDegrees; boolean r0 = ripped(); double put = between(-15, 15); g.setTurret(put); tele(between(-180, 180), 5);
                tally("Turret " + seed, ripped() && !r0, f("the first one ended at %.0f (remembers %.0f), a hand puts it at %.0f. The next one %s. INIT said: %s", was, saved, put, went(), initSaid)); m.stop(); break; }
            case "aside": {         // GOOD. Then a hand turns it far left while Turret Tune still runs, and STOP. Then TeleOp
                newRobot(seed); byHand(); go(300); if (!m.says("GOOD. The turret is tuned")) { m.stop(); break; } g.hand = -60; double goal = between(120, 172); m.runUntil(30, () -> g.turret() > goal); g.hand = 0; rest(0.3); double at = g.turret(); m.stop(); tele(between(-180, 180), 5);
                tally("Turret " + seed, ripped(), f("left at %.0f, remembers %.0f. TeleOp %s. INIT said: %s", at, MatchMemory.turretDegrees, went(), initSaid)); m.stop(); break; }
            case "bump": {          // a hand touches it somewhere in Part 2
                newRobot(seed); byHand(); triangle(); far(); m.runUntil(seed % 2 == 0 ? between(5.9, 8) : between(5, 95), () -> false); double at = g.turret(), v = (dice.nextBoolean() ? 1 : -1) * between(20, 400), len = between(0.05, 1.5); g.hand = v; rest(len); g.hand = 0; m.runUntil(300, () -> m.says("NEXT")); boolean mirrored = m.says("GOOD") && (Settings.Turret.WIRE_CLIMBS_LEFT != g.falls);
                tally("Turret " + seed, ripped() || mirrored, f("a hand at %.0f, %.0f fast for %.2f s. %s. %s", at, -v / 4, len, went(), screen())); m.stop(); break; }
            case "fastplay": {
                newRobot(seed); m.init(new TurretTune(), between(0.05, 0.6), null); m.start(); rest(0.3); sweeps(); tally("Turret " + seed, !m.says("Then press TRIANGLE"), screen()); m.stop(); break; }
            case "crossend": {      // straight, and then cross once more by accident while it's held at the left end
                newRobot(seed); byHand(); hand(leftEnd - 1, false); cross(); String s = screen(); go(300); String w = went(), s2 = screen(), n = numbers(); m.stop(); g.setTurret(0); boolean r0 = ripped(); tele(between(-180, 180), 5);
                tally("Turret " + seed, ripped(), f("before triangle: %s. Part 2 %s (%s) %s. TeleOp from the front %s", s, w, s2, n, went())); m.stop(); break; }
            case "quiet2": {        // the hub is quiet in Part 2. It stops. Hands put it at the front, cross, triangle
                newRobot(seed); byHand(); triangle(); far(); m.runUntil(between(12, 60), () -> false); p.hub.silence(between(0.3, 1.2)); m.runUntil(60, () -> m.says("NEXT")); rest(2.5); String s = screen(); double at = g.turret(); boolean r0 = ripped(); if (r0) p.broken.clear(); if (m.says("GOOD")) { m.stop(); break; } hand(0, false); String s1 = screen(); rest(0.3); cross(); String s2 = screen(); boolean ready = m.says("Then press TRIANGLE"); if (ready) go(300);
                tally("Turret " + seed, ripped() || r0, f("stopped at %.0f (already ripped by the quiet hub: %s): %s. At the front: %s. After cross: %s. Then %s, %s", at, r0, s, s1, s2, went(), screen())); m.stop(); break; }
            case "quiet2b": {       // the hub is quiet in Part 2. It stops. If the screen says press triangle, they press triangle
                newRobot(seed); byHand(); triangle(); far(); m.runUntil(between(12, 60), () -> false); double at0 = g.turret(); p.hub.silence(between(0.3, 1.2)); m.runUntil(60, () -> m.says("NEXT")); rest(2.5); String s = screen(); double at = g.turret(); boolean r0 = ripped(); if (m.says("GOOD")) { m.stop(); break; }
                boolean lies = Math.abs(ends2(s) - at) > 25 && !s.contains("start over"), ready = m.says("Then press TRIANGLE"); far(); if (ready) go(300); tally("Turret " + seed, lies, f("was at %.0f, stopped at %.0f (already ripped by the quiet hub: %s), the screen says %.0f; ready %s; then it %s; %s", at0, at, r0, ends2(s), ready, went(), screen())); m.stop(); break; }
            case "fast": {          // a very fast hand
                newRobot(seed); stops(); tuneOn(); double v = between(200, 1200); boolean ok = true; for (int i = 0; i < 5; i++) { double to2 = i % 2 == 0 ? leftEnd : rightEnd, w2 = Math.signum(to2 - g.turret()); double end = p.world.t + 8; while ((to2 - g.turret()) * w2 > 2 && p.world.t < end) { g.hand = -2 * w2 * v; rest(0.001); } g.hand = 0; rest(0.4); } hand(0, false); rest(0.3); cross(); String s = screen(); double[] e = ends(s);
                boolean wrong = m.says("Then press TRIANGLE") && !(Math.abs(e[1] - leftEnd) < 12 && Math.abs(e[0] + rightEnd) < 12); tally("Turret " + seed, wrong, f("%.0f fast, ends %.0f %.0f: %s", v, rightEnd, leftEnd, s)); m.stop(); break; }
        }
        System.out.println(only + ": " + rips + " bad of " + all + (wrongEnds > 0 ? ", wrong ends and still ready for Part 2: " + wrongEnds : ""));
    }
    static double[] ends(String s) { java.util.regex.Matcher x = java.util.regex.Pattern.compile("Ends: (-?\\d+) right, (-?\\d+) left").matcher(s); return x.find() ? new double[]{Double.parseDouble(x.group(1)), Double.parseDouble(x.group(2))} : new double[]{0, 0}; }
    static double ends2(String s) { java.util.regex.Matcher x = java.util.regex.Pattern.compile("It points (\\d+) degrees to its (LEFT|RIGHT)").matcher(s); return x.find() ? Double.parseDouble(x.group(1)) * (x.group(2).equals("LEFT") ? 1 : -1) : 999; }
    static void tuneless(double by) { g.setTurret(by); }
}
