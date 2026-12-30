package tests;
import bench.*;
import com.qualcomm.hardware.lynx.LynxModule;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.*;
import java.util.*;
/** The aiming code of TeleOp (TurretServos), fed like Robot.look() does it. The hub goes quiet right after an order. */
public class Quiet2 {
    static int sureButWrong;
    public static void main(String[] a) throws Exception {
        Measured.file = TempFolder.measured(); Broken.rememberSettings(); int seeds = Integer.parseInt(a[0]);
        for (int late : new int[]{0, 1, 3, 8}) {        // how many loops after the first order of the move
            double least = 9; int runs = 0, wrong = 0, sureWrong = 0, rip = 0, ripQuiet = 0; StringBuilder first = new StringBuilder();
            for (int seed = 1; seed <= seeds; seed++) for (double quiet = 0.3; quiet < 1.5; quiet += 0.05) {
                Tune.robot(seed); PretendRobot p = Tune.p; FakeTurretGears g = Tune.g; g.setItUp(); Settings.Turret.SERVO_RIGHT_END = -80; Settings.Turret.SERVO_LEFT_END = 165; Settings.Turret.SERVO_START_POWER = g.sticky + 0.02;
                Settings.Names.TURRET_SPIN_2_REVERSED = !g.mirror; double from = -78 + 20 * Tune.dice.nextDouble(), to = 90 + 60 * Tune.dice.nextDouble(); boolean back = seed % 2 == 0; if (back) { double x = from; from = to; to = x; }
                g.setTurret(from); MatchMemory.turretDegrees = from; MatchMemory.turretSeenMillis = System.currentTimeMillis();
                LynxModule hub = null; for (LynxModule h : p.map.getAll(LynxModule.class)) if (h.isParent()) hub = h;
                TurretServos t = new TurretServos(p.map, new ArrayList<>()); double target = from; double lastAns = p.world.t; boolean gone = false; int loops = -1; boolean silenced = false; double begin = p.world.t, silentAt = 0; boolean bad = false; runs++; double sureAngle = 0; boolean ripInQuiet = false; double said = 0, real = 0;
                p.broken.clear();
                while (p.world.t < begin + 6) {
                    if (p.world.t > begin + 1.5) target = to;
                    double[] v = new double[8]; Arrays.fill(v, Double.NaN); LynxModule.BulkData d = hub.getBulkData(); boolean ok = !d.isFake(); double at = p.world.t;
                    for (int i = 0; i < 4; i++) v[i] = ok ? d.getAnalogInputVoltage(i) : Double.NaN; for (int i = 4; i < 8; i++) v[i] = 0;
                    if (ok && gone) Motor.hubCameBack(); gone = !ok;
                    p.world.advance(0.004); t.look(v, p.world.t - at, ok); t.turnTo(target, 0);
                    if (loops < 0 && target == to && t.getPower() != 0) loops = 0; else if (loops >= 0) loops++;
                    if (loops == late && !silenced) { silenced = true; silentAt = p.world.t; p.hub.silence(quiet); }
                    boolean cable = g.turret() > 180 || g.turret() < -90;
                    if (silenced && p.world.t < silentAt + quiet + 0.02 && cable) ripInQuiet = true;
                    if (silenced && ok && t.isSure() && p.world.t > silentAt + quiet + 0.02 && Math.abs(t.getDegrees() - g.turret()) > 60 && !bad) { bad = true; said = t.getDegrees(); real = g.turret(); }
                    p.world.advance(0.016);
                }
                boolean cable = !p.broken.isEmpty(); if (ripInQuiet) ripQuiet++; else if (cable) rip++; if (cable) least = Math.min(least, quiet); if (cable && quiet < 0.62) System.out.println(String.format(Locale.US, "    RIP with quiet %.2f, seed %d, move %.0f to %.0f, went %.0f to %.0f, bad %s", quiet, seed, from, to, g.farRight, g.farLeft, bad)); if (bad) sureWrong++;
                if (bad && first.length() < 700) first.append(String.format(Locale.US, "    seed %d quiet %.2f move %.0f to %.0f: it is sure of %.0f, really %.0f; went %.0f to %.0f %s\n", seed, quiet, from, to, said, real, g.farRight, g.farLeft, cable ? "CABLE" : ""));
            }
            sureButWrong += sureWrong; System.out.println(String.format("shortest quiet that ripped " + String.format("%.2f", least) + ". TeleOp aiming, quiet starts %d loops after the first order: %d runs, SURE but 180 off %d, cable ripped after the quiet %d (in the quiet itself %d)\n%s", late, runs, sureWrong, rip, ripQuiet, first));
        }
    }
}
