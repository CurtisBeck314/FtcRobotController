package tests;
import java.io.File;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.*;
import static tests.Broken.*;
import static tests.Tele.*;

/** Does autonomous notice a dead pod, at every speed, and never blame a good one? -Drub=2 makes the robot harder to push. */
public final class Pods {
    public static void main(String[] a) throws Exception {
        Measured.file = File.createTempFile("measured", ".txt"); Measured.file.delete(); Broken.rememberSettings(); double rub = Double.parseDouble(System.getProperty("rub", "1"));
        for (double speed : new double[]{8, 12, 15, 20, 30, 45, 60}) for (int kind = 0; kind < 3; kind++) {
            StringBuilder out = new StringBuilder(); final int k = kind; boolean hit = false; int blamed = 0, parked = 0, times = 0;
            for (int plan = 0; plan < 4; plan++) for (int side = 0; side < 2; side++) {
                double[] at = {0}; double[] far = {0};
                auto(900 + plan, side == 0, plan, () -> { Settings.Drive.AUTO_SPEED = speed; p.chassis.rubNm *= rub; p.pinpoint.forwardStuck = k == 1; p.pinpoint.sidewaysStuck = k == 2; }, t -> { if (at[0] == 0 && String.valueOf(r.position.getWhyLost()).contains("pod didn't")) at[0] = t; });
                times++; if (at[0] > 0) blamed++; if (isParked()) parked++; if (hitHive) hit = true;
                out.append(String.format("  %d%s %s (%.0f, %.0f)%s", plan, side == 0 ? "r" : "b", at[0] > 0 ? String.format("noticed %.1f", at[0]) : "-", p.chassis.x, p.chassis.y, hitHive ? " HIVE" : ""));
            }
            boolean ok = !hit && (k == 0 ? blamed == 0 : true);
            System.out.printf("%s %.0f in/s, %s: noticed in %d of %d, parked %d%s%n", ok ? "PASS" : "FAIL", speed, k == 0 ? "good pods" : k == 1 ? "forward pod dead" : "sideways pod dead", blamed, times, parked, ok && !Boolean.getBoolean("each") ? "" : out);
        }
    }
}
