package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import java.util.*;
import static tests.Tele.*;

/** Does TeleOp get all four out when the rollers have gaps? "./java.sh tests.Gaps 15 15" is a gap that slows a ball by 15 in/s2 and a transfer that speeds one up by 15 in/s2. Prints balls out and seconds, for lots of ways to back up. */
public final class Gaps {
    public static void main(String[] a) throws Exception {
        org.firstinspires.ftc.teamcode.robot.Measured.file = TempFolder.measured(); shooterTuned(); PretendRobot.layout = 1;
        double slow = Double.parseDouble(a[0]), grip = Double.parseDouble(a[1]), times = a.length > 2 ? Double.parseDouble(a[2]) : 1;
        double[][] ways = {{0, 0, 0}, {3, 0.1, 0}, {3, 0.2, 0}, {3, 0.35, 0}, {3, 0.2, 0.1}, {3, 0.35, 0.1}, {3, 0.6, 0.2}};
        for (double[] w : ways) {
            Settings.Transfer.BACK_UP_TRIES = (int) w[0]; Settings.Transfer.BACK_UP_SECONDS = w[1]; Settings.Transfer.BACK_UP_INTAKE_SECONDS = w[2]; String text = "";
            for (String button : new String[]{"a", "x", "b"}) { int out = 0, done = 0, fell = 0; double time = 0; for (int seed = 0; seed < 6; seed++) {
                scene(100 + seed, true, -35 + seed, -50, 60, 0); p.gaps = true; p.gapSlow = slow; p.transferGrip = grip; p.transferTimes = times; p.chain.clear(); for (int i = 0; i < 4; i++) p.chain.add(new double[]{14.6 - 2.8 * i, 0}); p.onBoard = 4; r.balls.setOnBoard(4); m.run(1.2, null); double t0 = m.time();
                press(b -> { if (button.equals("a")) m.pad1.a = b; else if (button.equals("x")) m.pad1.x = b; else m.pad1.b = b; }); m.runUntil(12, () -> r.balls.getOnBoard() == 0 && !r.shooting.isFeeding()); out += p.shot; if (p.shot == 4) done++; time += m.time() - t0; fell += p.fellOut; m.stop();
            } text += f("   %s: %2d of 24 out, %d full, %.1f s, %d fell", button, out, done, time / 6, fell); }
            System.out.println(f("tries %.0f back %.2f intake %.2f", w[0], w[1], w[2]) + text);
        }
        System.exit(0);
    }
}
