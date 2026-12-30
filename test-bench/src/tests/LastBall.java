package tests;
import org.firstinspires.ftc.teamcode.Settings; import java.util.*; import bench.*;
/** How long the last ball takes, and if it falls out the front. Balls start somewhere, not always in the best place.  ./java.sh [-Dsec=0.2 -Din=0.2 -Dafter=0.35 -Dtries=3] tests.LastBall 60 1 */
public final class LastBall {
    static double d(String n, double v) { return Double.parseDouble(System.getProperty(n, "" + v)); }
    public static void main(String[] a) throws Exception { Broken.rememberSettings(); int n = Integer.parseInt(a[0]), balls = Integer.parseInt(a[1]); Random dice = new Random(4); int shot = 0, out = 0; List<Double> took = new ArrayList<>();
        for (int i = 0; i < n; i++) { Broken.reset(); double first = 8 + 6.5 * dice.nextDouble();
            Broken.teleOp(300 + i, true, -32, -50, 60, balls, () -> { Settings.Transfer.BACK_UP_SECONDS = d("sec", Settings.Transfer.BACK_UP_SECONDS); Settings.Transfer.BACK_UP_INTAKE_SECONDS = d("in", Settings.Transfer.BACK_UP_INTAKE_SECONDS); Settings.Transfer.BACK_UP_AFTER = d("after", Settings.Transfer.BACK_UP_AFTER); Settings.Transfer.BACK_UP_TRIES = (int) d("tries", Settings.Transfer.BACK_UP_TRIES);
                Tele.p.transferGrip = d("grip", Tele.p.transferGrip); Tele.p.transferTimes = d("times", Tele.p.transferTimes); Tele.p.transferFrom = d("up", Tele.p.transferFrom); Tele.p.gapSlow = d("slowing", Tele.p.gapSlow); Tele.p.chain.clear(); for (int k = 0; k < balls; k++) Tele.p.chain.add(new double[]{first - 2.8 * k, 0}); });
            Match m = Tele.m; m.run(0.3, null); double[] t0 = {0}; m.pad1.a = true; m.run(0.1, null); m.pad1.a = false; m.runUntil(9, () -> { if (t0[0] == 0 && Tele.p.isGateOpen() && Tele.p.transfer.real() > 0.5) t0[0] = m.time(); return Tele.p.shot >= balls || Tele.p.fellOut > 0; });
            shot += Tele.p.shot; out += Tele.p.fellOut; if (Tele.p.shot >= balls) took.add(m.time() - t0[0]); m.stop(); }
        Collections.sort(took); System.out.printf("%d of %d shot, %d fell out, half within %.2f s, 90%% within %.2f s, slowest %.2f\n", shot, n * balls, out, took.isEmpty() ? 0 : took.get(took.size() / 2), took.isEmpty() ? 0 : took.get(took.size() * 9 / 10), took.isEmpty() ? 0 : took.get(took.size() - 1)); System.exit(0); } }
