package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.checks.TurretTune;
import org.firstinspires.ftc.teamcode.robot.*;
import java.util.*;
import static tests.Tune.*;
import static tests.People.*;

/** Tuned on a good day, and at the qualifier the turret rubs more. Does TeleOp still shoot all four? args: from to [least power that turns it]... */
public class Rubs {
    public static void main(String[] a) throws Exception {
        Measured.file = TempFolder.measured(); Broken.rememberSettings();
        for (int k = 2; k < a.length; k++) {
            double rub = Double.parseDouble(a[k]); int shots = 0, hits = 0, runs = 0, off = 0, slow = 0; double late = 0;
            for (int seed = Integer.parseInt(a[0]); seed < Integer.parseInt(a[1]); seed++) {
                Match.thinking = 0.0008; robot(seed); double was = g.sticky; byHand(); go(400); if (!m.says("GOOD. The turret is tuned")) { m.stop(); continue; } m.stop();
                Random r = new Random(seed * 91);
                for (int i = 0; i < 4; i++) {
                    g.sticky = rub; g.drag = Math.min(g.drag, rub * 0.6); double front = -4 + 60 * r.nextDouble(); g.setTurret(front); MatchMemory.turretDegrees = front; MatchMemory.turretSeenMillis = System.currentTimeMillis();
                    int s = p.shot, h = p.hits; tele(-180 + 360 * r.nextDouble(), 8); shots += p.shot - s; hits += p.hits - h; runs++; if (!screen().contains("Turret")) slow++; if (screen().contains("It's off")) off++;
                    if (p.shot - s < 4 && Boolean.getBoolean("v")) System.out.println("seed " + seed + " shot " + (p.shot - s) + " turret " + Math.round(g.turret()) + " " + screen().substring(0, Math.min(300, screen().length())));
                    m.stop();
                }
                g.sticky = was;
            }
            System.out.printf(Locale.US, "turns at %.2f power: %d matches, shot %.2f, in %.2f of 4, turret switched itself off %d%n", rub, runs, shots / (double) runs, hits / (double) runs, off);
        }
    }
}
