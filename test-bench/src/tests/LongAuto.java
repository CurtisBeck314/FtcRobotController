package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.opmodes.*;
import org.firstinspires.ftc.teamcode.robot.*;

/** Runs one autonomous plan many times with different luck. java.sh tests.LongAuto plan times. -Dspeed=30 drives slower, -Dpartner=4 is how many the partner gets in on the far side. */
public final class LongAuto {
    public static void main(String[] a) {
        int plan = Integer.parseInt(a[0]), times = Integer.parseInt(a[1]); int partner = Integer.getInteger("partner", 0); double partnerAt = Double.parseDouble(System.getProperty("partnerAt", "9"));
        if (System.getProperty("speed") != null) Settings.Drive.AUTO_SPEED = Double.parseDouble(System.getProperty("speed"));
        double tips = 0, two = 0, parked = 0, hits = 0, shot = 0, five = 0, third = 0, latest = 0, sum = 0, points = 0; java.util.Map<String, Integer> rules = new java.util.TreeMap<>();
        for (int n = 0; n < times; n++) {
            MatchMemory.forget(); boolean blue = n % 2 == 1; int s = blue ? -1 : 1;
            PretendRobot r = new PretendRobot(100 + n); Match m = new Match(r); r.setAlliance(!blue); r.onBoard = 4; r.spills = true; r.speedError = 0.01 * PretendRobot.random(n).nextGaussian();
            r.place(-13 * s, -61.4 * s, blue ? 270 : 90); Try.garden(r, !blue); Try.choose(m, new MainAuto(), !blue, plan);
            m.start(); double[] done = {0, 0}; int[] before = {-1}; String[] was = {""};
            m.run(30, t -> { String mode = m.screen.isEmpty() ? "" : m.screen.get(0); if (Boolean.getBoolean("steps") && !mode.equals(was[0])) { was[0] = mode; System.out.printf("  %.2f %s has %d, thinks %d, shots felt %d%n", t, mode, r.onBoard, Bot.of(m.op).balls.getOnBoard(), Bot.of(m.op).balls.getShots()); } if (done[0] == 0 && mode.contains("Finished")) done[0] = t; if (t > partnerAt && done[1] == 0) { done[1] = 1; if (r.tips == 1) r.weight += partner; }
                if (before[0] < 0 && mode.contains("on the floor")) before[0] = r.pickedUp; });
            m.stop(); r.world.advance(1);
            boolean park = Math.abs(r.chassis.x * s + 58) < 4 && Math.abs(r.chassis.y * s - 34.5) < 5 && !r.chassis.touchedWall;
            tips += r.tips; if (r.tips >= 2) two++; if (park) parked++; hits += r.hits; shot += r.shot; if (r.timesOverFour > 0) five++; if (before[0] >= 0) third += r.pickedUp - before[0]; double end = done[0] == 0 ? 30 : done[0]; latest = Math.max(latest, end); sum += end;
            points += 20 * r.tips + (park ? 8 : 0);
            for (String b : r.broken) rules.merge(b.substring(b.indexOf(':') + 1), 1, Integer::sum);
            if (Boolean.getBoolean("each")) System.out.printf("%d: tips %d at %s, shot %d in %d, picked %d, ended %.1f s at (%.0f, %.0f) holding %d%n", n, r.tips, r.tipTimes, r.shot, r.hits, r.pickedUp, end, r.chassis.x, r.chassis.y, r.onBoard);
        }
        System.out.printf("plan %d: %.1f points, tips %.2f, two tips %.0f%%, parked %.0f%%, shot %.1f, in %.1f, off the floor %.1f, held five in %.0f%%, done at %.1f s (latest %.1f) %s%n", plan, points / times, tips / times, 100 * two / times, 100 * parked / times, shot / times, hits / times, third / times, 100 * five / times, sum / times, latest, rules);
    }
}
