package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.robot.*;
import java.util.*;
import static tests.Tune.*;
/** circle in Part 2: alone, with OPTIONS held, on the second gamepad. Seconds until power 0 for good. */
public class Circle {
    public static void main(String[] a) throws Exception {
        Measured.file = TempFolder.measured(); Broken.rememberSettings();
        for (String how : new String[]{"alone", "tap 15 ms", "options held", "pad 2"}) { double worst = 0; int no = 0, n = 0;
            for (int seed = 1; seed < 16; seed++) { robot(seed); byHand(); triangle(); m.runUntil(between(0.5, 80), () -> m.says("NEXT")); if (m.says("NEXT")) { m.stop(); continue; } n++; double t = p.world.t;
                if (how.equals("options held")) { m.pad1.start = true; rest(0.05); } if (how.equals("pad 2")) m.pad2.b = true; else m.pad1.b = true; if (how.startsWith("tap")) rest(0.015); else rest(0.15); m.pad1.b = m.pad1.start = m.pad2.b = false;
                m.runUntil(3, () -> m.says("STOPPED")); if (!m.says("STOPPED")) no++; else worst = Math.max(worst, p.world.t - t); m.stop(); }
            System.out.println(f("circle %s: %d runs, didn't stop %d, slowest %.2f s", how, n, no, worst)); }
    }
}
