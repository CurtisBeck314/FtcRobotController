package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.checks.FeedStudy;
import org.firstinspires.ftc.teamcode.robot.*;
import java.util.*;
import static tests.Tele.*;

/** Plays the whole "Feed Study" by itself: balls roll in whenever it's ready. "./java.sh tests.Feed 3 15 1.2" is seed 3, gaps that slow a ball by 15 in/s2, a ball that takes 1.2 joules at 3000 RPM. */
public final class Feed {
    static Object get(String name) { try { java.lang.reflect.Field x = FeedStudy.class.getDeclaredField(name); x.setAccessible(true); return x.get(m.op); } catch (Exception e) { throw new RuntimeException(e); } }
    static String step() { return get("step").toString(); }
    public static void main(String[] a) throws Exception {
        long seed = a.length > 0 ? Long.parseLong(a[0]) : 1; Measured.file = TempFolder.measured(); shooterTuned(); PretendRobot.realNumbers(); Settings.Counting.RPM_PER_BALL = 100; MatchMemory.forget(); PretendRobot.layout = 1;
        p = new PretendRobot(seed); p.gaps = true; if (a.length > 1) p.gapSlow = Double.parseDouble(a[1]); if (a.length > 2) p.ballJoules = Double.parseDouble(a[2]); if (a.length > 3) p.transferGrip = Double.parseDouble(a[3]); int jam = a.length > 4 ? Integer.parseInt(a[4]) : -1; p.transferTimes = Double.parseDouble(System.getProperty("transfer", "1"));
        m = new Match(p); Settings.Switches.SAVE_LOG_FILES = false; p.place(-12.75, -45, 90); m.init(Boolean.getBoolean("burst") ? new org.firstinspires.ftc.teamcode.checks.BurstStudy() : new FeedStudy(), 0.5, null); m.start();
        String last = ""; double nextBall = 1; int seen = 0, outSeen = 0, outBefore = 0, round = 0; double worst = 0;
        while (m.time() < 900 && !step().equals("DONE")) {
            m.run(0.02, null); String now = step();
            if (now.equals("PICK_UP") && m.time() > nextBall && p.floor.isEmpty() && p.onBoard < 4) { if (jam == round && p.onBoard == 1) { p.jamAt = 1; jam = -1; } p.floor.add(new double[]{p.chassis.x + 10 * Math.cos(p.chassis.h), p.chassis.y + 10 * Math.sin(p.chassis.h)}); nextBall = m.time() + 1.2; }
            if (!now.equals(last)) { if (Boolean.getBoolean("steps")) System.out.println(f("%7.2f %-10s on board %d, shot %d, fell out %d, wheel %.0f, chain %s", m.time(), now, p.onBoard, p.shots.size(), p.fellOut, p.wheelRpm(), chain())); if (now.equals("OUT")) { round++; System.out.println(f("round %d: really shot %d, it says %s, left inside %d, line: %s", round, p.shots.size() - outBefore, get("out"), p.onBoard, m.screen.size() > 3 ? "" : "")); outBefore = p.shots.size(); } last = now; }
            if (Boolean.getBoolean("dips") && round < 3) { while (seen < p.shots.size()) { double[] q = p.shots.get(seen++); System.out.println(f("      ball out at %.3f, wheel %.0f", q[0], q[1])); } int o = (int) get("out"); if (o != outSeen) { if (o > outSeen) System.out.println(f("      dip %d at %.3f", o, p.world.t)); outSeen = o; } }
            if (now.matches("PICK_UP|PAUSE|DONE|SIGNAL|UNJAM") && p.shooter.real() > 0) worst = 1;
        }
        System.out.println(f("SUM seed %d: %.0f s, %s, shots %d, hub drops %d, wheel on while loading %s", seed, m.time(), step(), p.shots.size(), p.hubDrops, worst > 0)); for (String s : m.screen) System.out.println("   | " + s);
        m.stop(); for (java.io.File x : Measured.file.getParentFile().listFiles()) if (x.getName().startsWith("feed-") && x.getName().endsWith("csv") && Boolean.getBoolean("file")) for (String s : java.nio.file.Files.readAllLines(x.toPath())) System.out.println(s);
        System.exit(0);
    }
    static String chain() { StringBuilder b = new StringBuilder(); for (double[] c : p.chain) b.append(f("%.1f ", c[0])); return b.toString(); }
}
