package tests;
import bench.*;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.checks.*;
import org.firstinspires.ftc.teamcode.opmodes.*;
import org.firstinspires.ftc.teamcode.robot.*;
import org.firstinspires.ftc.teamcode.shared.*;
import java.util.*;

/** What people do with the turret after Turret Tune said GOOD, and what TeleOp does then. The cable must never reach the chain. ./java.sh tests.TurretLater SCENE */
public class TurretLater {
    static String f(String s, Object... a) { return String.format(Locale.US, s, a); }
    static Match m() { return Tune.m; }
    static FakeTurretGears g() { return Tune.g; }
    static PretendRobot p() { return Tune.p; }
    static String find(String s) { for (String q : m().screen) if (q.contains(s)) return q; return ""; }
    static void sleep() { try { Thread.sleep(120); } catch (InterruptedException e) { } }
    /** So many seconds go by between two programs. */
    static void later(double seconds) { p().world.advance(Math.min(5, seconds)); MatchMemory.turretSeenMillis -= (long) (1000 * seconds); MatchMemory.savedAtMillis -= (long) (1000 * seconds); }
    static void far0() { g().farLeft = -999; g().farRight = 999; }
    static void pose() { PretendRobot p = p(); p.setAlliance(true); p.place(-45, -30, 40); p.pinpoint.knowsWhereWeAre(); p.onBoard = 4; p.weight = -1000; MatchMemory.savedAtMillis = System.currentTimeMillis(); MatchMemory.alliance = Alliance.RED; MatchMemory.pose = Pose.degrees(-45, -30, 40); MatchMemory.poseGood = true; MatchMemory.ballsOnBoard = 4; MatchMemory.hiveUp = HiveSide.AUDIENCE; MatchMemory.hiveWeight = -1000; Settings.Position.CHECKED = true; }
    static String tele(double turns) {
        pose(); p().broken.clear(); Tune.m = new Match(p()); MainTeleOp t = new MainTeleOp(); m().init(t, 1.2, null); String asks = m().says("WHERE DOES") ? "asks" : m().says("Not using the turret") ? "NOT USING" : "sure"; Robot b = Bot.of(t); double thinks = Math.toDegrees(b.turret.getAngle()), real = g().turret();
        m().start(); far0(); m().run(0.3, null);
        for (int i = 0; i < turns; i++) { int k = i; m().run(1.2, q -> m().turnX(k % 2 == 0 ? 0.6 : 0.6)); m().turnX(0); m().run(0.5, null); }
        String s = f("TeleOp INIT %s, thinks %.0f, really %.0f; then went %.0f to %.0f, broken %s", asks, thinks, real, g().farRight, g().farLeft, p().broken); m().stop(); return s;
    }
    /** Turret Tune says GOOD, and nobody pressed STOP yet. */
    static boolean tuned(int seed) { Match.thinking = 0.0008; Tune.robot(seed); if (System.getProperty("tip") != null) g().start = 240; Tune.byHand(); Tune.go(400); return m().says("GOOD. The turret is tuned"); }
    /** After GOOD somebody does what the TIP says: lifts the gear off, turns it a quarter turn, and does Part 1 again, without STOP. */
    static void gear(int seed, int way) {
        if (!tuned(seed)) { System.out.println("seed " + seed + " not tuned"); return; }
        String tip = find("TIP"); double from = g().start; for (int i = 0; i <= 50; i++) { g().start = from + way * 90 * i / 50.0; Tune.rest(0.02); }
        Tune.hand(Tune.leftEnd, false); Tune.hand(Tune.rightEnd, true); Tune.hand(Tune.leftEnd, true); Tune.hand(Tune.rightEnd, true); Tune.hand(0, false); Tune.rest(0.4); Tune.cross(); Tune.triangle(); Tune.rest(0.3); String next = find("NEXT");
        boolean gone = m().says("IS GONE"), checked = Settings.Turret.SERVOS_CHECKED; m().stop(); later(60);
        String front = tele(8); Tune.g.hand = 0; g().setTurret(60); later(60); String side = tele(10);
        Tele.check(f("Turret Tune, seed %d: the gear goes on differently after GOOD (%s), and Part 1 again: the old GOOD is gone", seed, way > 0 ? "one way" : "the other way"), !tip.isEmpty() && gone && !checked && front.contains("NOT USING") && side.contains("NOT USING") && side.contains("broken []"), next + " | " + front + " | " + side);
    }
    /** After GOOD, still in the same program, somebody turns it far left by hand, and presses cross there. Then STOP and TeleOp right away. */
    static void cross(int seed, double at, double seconds) {
        if (!tuned(seed)) { System.out.println("seed " + seed + " not tuned"); return; }
        Tune.hand(at, false); Tune.rest(0.4); Tune.cross(); String s = String.join(" / ", m().screen); m().stop(); later(seconds);
        double says = MatchMemory.turretDegrees; String then = tele(8);
        Tele.check(f("Turret Tune, seed %d: cross at %.0f left after GOOD, and TeleOp right after it", seed, at), Math.abs(says - at) < 3 && then.contains("broken []"), f("remembers %.0f, ", says) + then + "   SCREEN " + s);
    }
    /** After GOOD: triangle once more, and then circle or STOP in the middle of Part 2. */
    static void again(int seed, double when) {
        if (!tuned(seed)) { System.out.println("seed " + seed + " not tuned"); return; }
        Tune.triangle(); m().runUntil(when, () -> m().says("NEXT")); Tune.press(b -> m().pad1.b = b); Tune.rest(2); boolean says = m().says("IS GONE"), checked = Settings.Turret.SERVOS_CHECKED; String s = String.join(" / ", m().screen); m().stop();
        Tele.check(f("Turret Tune, seed %d: triangle again after GOOD, and circle after %.0f s: the screen says it when GOOD is gone", seed, when), checked != says, f("still good %s, says it's gone %s   SCREEN ", checked, says) + s);
    }
    /** One loop takes very long, at every moment of a swing toward an end. Nothing else is wrong. */
    static void stall(int seed, double q) {
        if (!After.tune(seed)) { System.out.println("seed " + seed + " not tuned"); return; }
        After.r = new Random(seed); double L = Settings.Turret.SERVO_LEFT_END, R = Settings.Turret.SERVO_RIGHT_END, worst = -99; int n = 0, rip = 0; String eg = "";
        for (int side = 0; side < 2; side++) for (double start : side == 0 ? new double[]{R, 0, 60, 110} : new double[]{L, 60, 20, -10}) for (double when = 0.01; when < 0.9; when += 0.06) {
            double end = side == 0 ? L : R; After.place(start, start); After.begin(); m().start(); After.go(0.4, start); far0(); After.op.target = end; m().thinking = 0.01; m().run(when, null); double at = g().turret(), sp = -g().speed / 2; m().thinking = q; m().run(0.001, null); m().thinking = 0.01; m().run(1.5, null); m().thinking = 0.0008; n++;
            double past = Math.max(g().farLeft - 180, -90 - g().farRight); if (past > 0) rip++; if (past > worst) { worst = past; eg = f("from %.0f to %.0f, %.2f s after it started, at %.0f turning %.0f: went %.0f to %.0f", start, end, when, at, sp, g().farRight, g().farLeft); } m().stop(); }
        Tele.check(f("The turret swings to an end, seed %d, and one loop takes %.1f s: the cable never reaches the chain", seed, q), rip == 0, f("past it %d of %d times, the farthest %.0f degrees (minus: it stayed that far away). %s", rip, n, worst, eg));
    }
    /** The hand is careful and stops early on the left. The program asks for "its left", and somebody who stands in front of the robot turns it to the other side. */
    static void left(int seed, double stops) {
        Match.thinking = 0.0008; Tune.robot(seed); m().init(new TurretTune(), 1.2, null); m().start(); Tune.rest(0.3); double right = Tune.rightEnd;
        Tune.hand(stops, false); Tune.hand(right, true); Tune.hand(stops, true); Tune.hand(right, true); Tune.hand(stops, true); Tune.hand(right * 0.98, true); Tune.hand(0, false); Tune.rest(0.4); Tune.cross(); String asks = find("NEXT");
        Tune.hand(-30, false); Tune.rest(0.2); Tune.press(b -> m().pad1.dpad_left = b); String then = find("It points"); Tune.hand(0, false); Tune.rest(0.3); String next = find("NEXT"); Tune.go(300); String end = m().screen.get(0); m().stop();
        Tele.check(f("Turret Tune, seed %d: the hand stops at %.0f left, and D-pad left on the wrong side: it doesn't start with left and right swapped", seed, stops), asks.contains("press D-pad left") && next.contains("hasn't been to its left end") && !Settings.Turret.SERVOS_CHECKED && !end.contains("GOOD."), f("%s | %s | %s | %s", asks, then, next, end));
    }
    public static void main(String[] a) throws Exception {
        Measured.file = TempFolder.measured(); Broken.rememberSettings(); int from = a.length > 1 ? Integer.parseInt(a[1]) : 0, to = a.length > 2 ? Integer.parseInt(a[2]) : 1;
        for (int seed = from; seed < to; seed++) switch (a[0]) {
            case "gear": System.setProperty("tip", "yes"); gear(seed, 1); gear(seed, -1); break;
            case "cross": for (double at : new double[]{100, 165, 172}) cross(seed, at, 4); break;
            case "again": for (double at : new double[]{40, 120}) again(seed, at); break;
            case "stall": for (double q : new double[]{0.4, 0.5}) stall(seed, q); break;
            case "left": left(seed, 85); left(seed, 100); left(seed, 112); break;
            default: throw new IllegalArgumentException(a[0]);
        }
        System.out.println(Tele.passed + " passed, " + Tele.failed + " failed"); System.exit(0);
    }
}
