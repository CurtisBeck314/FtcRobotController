package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.robot.*;
import java.util.*;
import static tests.Tune.*;
import static tests.People.*;

/** The plug falls out in Part 2, it stops. A hand turns the turret far left to reach the plug, puts it in, and presses triangle if the screen says so. args: from to */
public class PlugOut {
    public static void main(String[] a) throws Exception {
        Measured.file = TempFolder.measured(); Broken.rememberSettings(); int n = 0, asks = 0, rip = 0; Map<String, Integer> why = new TreeMap<>(); double most = 0;
        for (int seed = Integer.parseInt(a[0]); seed < Integer.parseInt(a[1]); seed++) {
            robot(seed); byHand(); triangle(); m.runUntil(between(6, 40), () -> m.says("NEXT")); double at = g.turret(); g.wires = false; m.runUntil(30, () -> m.says("NEXT")); String s = screen(); rest(2); double real = g.turret();
            hand(between(100, leftEnd - 4), false); g.wires = true; rest(1.5); n++; String s2 = screen(); boolean ask = m.says("Then press TRIANGLE"); String key = s.replaceAll(" / .*", "") + (ask ? " -> ASKS FOR TRIANGLE" : ""); why.merge(key, 1, Integer::sum);
            double here = g.turret(); p.broken.clear(); far(); if (ask) { asks++; go(200); if (ripped()) rip++; most = Math.max(most, g.farLeft); System.out.println(f("seed %d: plug out at %.0f, stopped at %.0f, now at %.0f, the screen said it %.0f; went %s; %s", seed, at, real, here, ends2(s2), went(), screen().replaceAll(" / .*", ""))); }
            m.stop();
        }
        System.out.println(f("PlugOut %d runs, asks for triangle with the turret far left %d, ripped %d, farthest %.0f; %s", n, asks, rip, most, why));
    }
}
