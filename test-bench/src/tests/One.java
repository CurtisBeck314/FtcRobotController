package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.checks.*;
import org.firstinspires.ftc.teamcode.robot.*;
import java.util.*;
import static tests.Tele.*;

/** Plays "One Ball Tuner": balls roll in whenever it's ready. "./java.sh tests.One 3 2 15 60" is seed 3, a transfer twice as fast as its label, gaps that slow a ball by 15 in/s2, and rollers that speed one up by 60 in/s2. -Dfile=true prints what it wrote. */
public final class One {
    static Object get(String name) { try { java.lang.reflect.Field x = Class.forName("org.firstinspires.ftc.teamcode.checks.OneBall").getDeclaredField(name); x.setAccessible(true); return x.get(m.op); } catch (Exception e) { throw new RuntimeException(e); } }
    static String step() { return get("step").toString(); }
    public static void main(String[] a) throws Exception {
        long seed = Long.parseLong(a[0]); Measured.file = TempFolder.measured(); shooterTuned(); PretendRobot.realNumbers(); MatchMemory.forget(); PretendRobot.layout = 1;
        p = new PretendRobot(seed); p.gaps = true; p.transferTimes = Double.parseDouble(a[1]); p.gapSlow = Double.parseDouble(a[2]); p.transferGrip = Double.parseDouble(a[3]); if (a.length > 4) p.transferFrom = Double.parseDouble(a[4]); if (a.length > 5) p.ballJoules = Double.parseDouble(a[5]);
        p.weakTrigger = Taps.WEAK; p.transfer.encoderPlugged = false; p.lf.encoderPlugged = false; if (Taps.WIRE) p.lf.wireFrom = p.transfer;
        m = new Match(p); Settings.Switches.SAVE_LOG_FILES = false; p.place(-12.75, -45, 90); m.init(new OneBallTuner(), 0.5, null); m.start();
        String last = ""; double nextBall = 1; int seen = 0;
        while (m.time() < 900 && !step().matches("DONE|STOPPED")) {
            m.run(0.005, null); String now = step();
            if (now.equals("PICK_UP") && m.time() > nextBall && p.floor.isEmpty() && p.onBoard < 4) { p.floor.add(new double[]{p.chassis.x + 10 * Math.cos(p.chassis.h), p.chassis.y + 10 * Math.sin(p.chassis.h)}); nextBall = m.time() + 1.2; }
            if (Boolean.getBoolean("steps")) { while (seen < p.shots.size()) System.out.println(f("      ball out at %.3f, wheel %.0f", p.shots.get(seen)[0], p.shots.get(seen++)[1])); if (!now.equals(last)) System.out.println(f("%7.3f %-10s on board %d, it says %s, chain %s", m.time(), now, p.onBoard, get("left"), Feed.chain())); }
            last = now;
        }
        System.out.println(f("SUM seed %d: %.0f s, %s, shots %d, fell %d, hub drops %d, rounds %s, perfect in a row %s", seed, m.time(), step(), p.shots.size(), p.fellOut, p.hubDrops, get("round"), get("perfect"))); for (String s : m.screen) System.out.println("   | " + s);
        m.stop(); for (java.io.File x : Measured.file.getParentFile().listFiles()) if (x.getName().startsWith("feed-one") && Boolean.getBoolean("file")) for (String s : java.nio.file.Files.readAllLines(x.toPath())) System.out.println(s);
        System.exit(0);
    }
}
