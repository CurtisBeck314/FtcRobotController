package tests;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.aim.AimSettings;
import static tests.Broken.*;
import static tests.Tele.*;

/** B with the intake on, standing still: how many go in? "./java.sh tests.DriveHits <matches>". -Dvolts, -Ddelay. */
public final class DriveHits {
    public static void main(String[] a) throws Exception { rememberSettings(); int n = Integer.parseInt(a[0]), shot = 0, in = 0; boolean show = a.length > 1; double[] sum = new double[4];
        for (int i = 0; i < n; i++) { teleOp(300 + i, true, -20, -56, 80, 2, () -> { Settings.Shooter.BURST_VOLTS = BurstHits.d("volts", Settings.Shooter.BURST_VOLTS); AimSettings.feedDelay = BurstHits.d("delay", AimSettings.feedDelay); });
            press(b -> m.pad1.right_bumper = b); pressB(); double[] next = {0}; run(0.5, null); run(20, t -> { if (t > next[0]) { next[0] = t + 2.7; p.floor.clear(); rollIn(); } });
            shot += p.shot; in += p.hits; for (double[] s : p.shots) { if (show) System.out.printf("  %.2f  %.0f RPM  right %.1f  up %.1f  %s%n", s[0], s[1], s[2], s[3], s[4] > 0 ? "" : "MISS"); if (s[2] < 90) { sum[0]++; sum[1] += s[2]; sum[2] += s[3]; } }
            m.stop(); }
        System.out.printf("%d shot, %d in, %.0f%%; on average right %.1f, up %.1f%n", shot, in, 100.0 * in / shot, sum[1] / sum[0], sum[2] / sum[0]); }
}
