package tests;
import java.io.File;
import java.util.*;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.*;
import static tests.Broken.*;
import static tests.Tele.*;

/** The longest autonomous with one thing going wrong at a random time. java.sh tests.LongAutoTrouble from to */
public final class LongAutoTrouble {
    public static void main(String[] a) throws Exception {
        Measured.file = File.createTempFile("measured", ".txt"); Measured.file.delete(); Broken.rememberSettings();
        String[] names = {"nothing", "pinpoint gone 1 s", "pinpoint gone for good", "pinpoint blink", "pinpoint 0,0,0", "pinpoint jump", "hub silent 0.6 s", "someone in the way 3 s", "shooter encoder dead", "intake never picks up", "stuck 1 s", "no turret", "slow 25 in/s", "one ball sticks"};
        int[][] n = new int[names.length][6]; int plan = Integer.getInteger("plan", 4);
        for (int i = Integer.parseInt(a[0]); i < Integer.parseInt(a[1]); i++) {
            int w = i % names.length; double at = 0.3 + 21 * ((i * 0.6180339) % 1); boolean[] done = {false};
            try {
            auto(700 + i, (i / names.length) % 2 == 0, plan, () -> { p.spills = true; if (w == 8) p.shooter.encoderPlugged = p.helper.encoderPlugged = false; if (w == 9) p.ballNm = 0.01; if (w == 11) Settings.Turret.CHECKED = false; if (w == 12) Settings.Drive.AUTO_SPEED = 25; if (w == 13) p.feedGapSeconds = 0.75; }, t -> {
                if (w == 1) fault(t > at && t < at + 1); if (w == 2) fault(t > at);
                if (t > at && !done[0]) { done[0] = true; if (w == 3) p.pinpoint.powerBlink(0.4); if (w == 4) p.pinpoint.setTo(0, 0, 0); if (w == 5) p.pinpoint.jump(-30, 26, 0.5); if (w == 6) p.hub.silence(0.6); }
                if (w == 6 && t < at + 1) p.broken.clear();
                if (w == 7 || w == 10) p.chassis.stuck = t > at && t < at + (w == 7 ? 3 : 1);
            });
            } catch (Throwable x) { System.out.println("CRASH " + i + " " + names[w] + " " + x + " " + x.getStackTrace()[0]); }
            n[w][0]++; if (isParked()) n[w][1]++; if (!isSafe()) n[w][2]++; n[w][3] += p.tips; n[w][4] += p.shot; n[w][5] += p.hits;
            if (!isSafe() || (!isParked() && w != 2 && w != 1)) System.out.printf("  #%d %s at %.1f: tips %d, %s%s%n", i, names[w], at, p.tips, score(), danger());
        }
        for (int w = 0; w < names.length; w++) System.out.printf("%-24s parked %d of %d, unsafe %d, tips %.2f, shot %.1f, in %.1f%n", names[w], n[w][1], n[w][0], n[w][2], n[w][3] / (double) n[w][0], n[w][4] / (double) n[w][0], n[w][5] / (double) n[w][0]);
    }
}
