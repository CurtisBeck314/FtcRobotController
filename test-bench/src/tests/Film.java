package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.checks.*;
import org.firstinspires.ftc.teamcode.robot.*;
import java.util.*;
import static tests.Tele.*;

/** Plays "Film Shots": balls roll in whenever it's ready. "./java.sh tests.Film 3 1.5" is seed 3 and a ball that takes 1.5 joules. Prints every round. */
public final class Film {
    static List<double[]> rounds = new ArrayList<>();      // round, rpm, out, counted, smallest and biggest gap
    static double longest, fastest;
    static void forget() { new java.io.File(Measured.file.getParentFile(), "film-shots.txt").delete(); }
    static void start(long seed, double joules) {
        shooterTuned(); PretendRobot.realNumbers(); MatchMemory.forget(); forget(); PretendRobot.layout = 1; p = newRobot(seed); Taps.real(p); p.ballJoules = joules; m = new Match(p); p.place(-12.75, -45, 90); m.init(new FilmShots(), 0.5, null); m.start();
    }
    static Robot robot() { return (Robot) One.get("robot"); }
    static double nextBall;
    static void until(String steps, double seconds) {
        double end = m.time() + seconds; nextBall = Math.min(nextBall, m.time() + 1);
        while (m.time() < end && !One.step().matches(steps)) {
            m.run(0.005, null);
            if (One.step().equals("PICK_UP") && m.time() > nextBall && p.floor.isEmpty() && p.onBoard < 4) { p.floor.add(new double[]{p.chassis.x + 10 * Math.cos(p.chassis.h), p.chassis.y + 10 * Math.sin(p.chassis.h)}); nextBall = m.time() + 1.2; }
        }
    }
    static void play(long seed, double joules, int howMany) {
        rounds.clear(); longest = fastest = 0; start(seed, joules);
        while (rounds.size() < howMany + 2 && !One.step().matches("DONE|STOPPED")) {
            until("SPIN_UP|DONE|STOPPED", 60); if (!One.step().equals("SPIN_UP")) break;
            int first = p.shots.size(), counted = robot().balls.getShots(), round = (Integer) One.get("round"); double t = m.time(); double rpm = (Double) One.get("rpm"); until("OUT|DONE|STOPPED", 90); longest = Math.max(longest, m.time() - t);
            double least = 99, most = 0; for (int i = first; i < p.shots.size(); i++) { fastest = Math.max(fastest, p.shots.get(i)[1]); if (i > first) { double gap = p.shots.get(i)[0] - p.shots.get(i - 1)[0]; least = Math.min(least, gap); most = Math.max(most, gap); } }
            rounds.add(new double[]{round + 1, rpm, p.shots.size() - first, robot().balls.getShots() - counted, least, most}); until("PICK_UP|DONE|STOPPED", 20); if (rounds.size() == howMany && howMany < 6) break;
        }
    }
    static String show() { StringBuilder text = new StringBuilder(); for (double[] r : rounds) text.append(f("[%.0f: %.0f RPM, %.0f out, %.0f counted, %.2f to %.2f s] ", r[0], r[1], r[2], r[3], r[4], r[5])); return text + f("longest %.0f s, fastest %.0f, %s, hub drops %d", longest, fastest, One.step(), p.hubDrops); }
    static void check(String name) {
        int good = 0, apart = 0; for (double[] r : rounds) { if (r[2] == 4 && r[3] == 4) good++; if (r[0] <= 4 ? r[4] > 1.8 && r[5] - r[4] > 0.4 : r[4] < 0.3) apart++; }
        Tele.check(name + ": six rounds of four, one by one and then all at once, and it counts them", rounds.size() == 6 && good >= 5 && apart >= 5 && One.step().equals("DONE") && fastest < 3050 && longest < 22, show()); m.stop();
    }
    public static void main(String[] a) throws Exception {
        Measured.file = TempFolder.measured(); play(Long.parseLong(a[0]), a.length > 1 ? Double.parseDouble(a[1]) : 1.5, 6); check("Film Shots seed " + a[0]);
        for (java.io.File x : Measured.file.getParentFile().listFiles()) if (x.getName().startsWith("feed-one") && Boolean.getBoolean("file")) for (String s : java.nio.file.Files.readAllLines(x.toPath())) System.out.println(s);
        System.exit(0);
    }
}
