package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import java.util.*;
import static tests.Broken.*;

/** How many of ball 1, 2, 3 and 4 go in, and how fast was the wheel? "./java.sh tests.BurstHits <spots> [trim]". -Dvolts, -Dfrom and -Dfor are the BURST settings, -Dgrip, -Dtimes and -Djoules how the pretend robot feeds. */
public final class BurstHits {
    static double d(String n, double e) { return Double.parseDouble(System.getProperty(n, "" + e)); }
    public static void main(String[] a) throws Exception { Broken.rememberSettings(); int n = Integer.parseInt(a[0]); double trim = a.length > 1 ? Double.parseDouble(a[1]) : 0; boolean full = !Boolean.getBoolean("slowly");
        double[] in = new double[8], count = new double[8], off = new double[8], up = new double[8]; double took = 0; double[] when = new double[8]; Random dice = new Random(5); int rounds = 0;
        for (int i = 0; i < n; i++) {
            double x = -60 + 55 * dice.nextDouble(), y = -65 + 40 * dice.nextDouble(), h = 360 * dice.nextDouble(); Broken.reset();
            Broken.teleOp(200 + i, true, x, y, h, 4, () -> { Settings.Transfer.FULL_PUSH = full; Settings.Shooter.SPEED_TRIM = trim; Settings.Shooter.BURST_VOLTS = d("volts", Settings.Shooter.BURST_VOLTS); Settings.Shooter.BURST_FROM = d("from", Settings.Shooter.BURST_FROM); Settings.Shooter.BURST_FOR = d("for", 0.3); Tele.p.transferGrip = d("grip", 150); Tele.p.transferTimes = d("times", Tele.p.transferTimes); Tele.p.ballJoules = d("joules", 1.5); }); double t0 = Tele.p.world.t; PretendRobot p = Tele.p; Match m = Tele.m; m.pad1.a = true; m.run(0.1, null); m.pad1.a = false; double[] goal = {0}, push = {0};
            m.runUntil(8, () -> { if (Tele.r.now.wheelTargetRpm > 500) goal[0] = Tele.r.now.wheelTargetRpm; if (push[0] == 0 && p.isGateOpen() && p.transfer.real() > 0.5) push[0] = p.world.t; return p.shot >= 4; }); m.run(0.5, null); if (p.shot < 4) { m.stop(); continue; } rounds++;
            for (int k = 0; k < 4; k++) when[k] += p.shots.get(k)[0] - push[0]; took += p.shots.get(3)[0] - t0; for (int k = 0; k < Math.min(8, p.shots.size()); k++) { double[] s = p.shots.get(k); count[k]++; in[k] += s[4]; off[k] += s[1] - goal[0]; if (s[2] != 99) up[k] += s[3]; } m.stop();
        }
        System.out.printf("%d rounds, %.2f s until ball 4%n", rounds, took / rounds); for (int k = 0; k < 4; k++) System.out.printf("ball %d: %.0f%% in, wheel %.0f RPM from its target, crosses %.1f in up, %.2f s after the push%n", k + 1, 100 * in[k] / count[k], off[k] / count[k], up[k] / count[k], when[k] / rounds);
    }
}
