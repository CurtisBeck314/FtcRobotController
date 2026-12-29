package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.checks.*;
import org.firstinspires.ftc.teamcode.robot.*;
import java.io.File;
import java.util.*;
/** Runs the real "2 Shooter Tuner" on differently built shooters. */
public final class TunerSweep {
    static double ks0, kv0, ka0, kp0;
    public static void main(String[] a) throws Exception {
        Measured.file = File.createTempFile("measured", ".txt"); Measured.file.delete();
        ks0=Settings.Shooter.KS; kv0=Settings.Shooter.KV; ka0=Settings.Shooter.KA; kp0=Settings.Shooter.KP;
        for (boolean one : new boolean[]{a[0].equals("1")}) for (double inertia : new double[]{2.5e-4, 5e-4, 1e-3, 2e-3}) for (double rub : new double[]{0.01, 0.03}) for (double drag : new double[]{2e-5, 1e-4}) {
            Measured.forgetAll(); Settings.Shooter.KS=ks0; Settings.Shooter.KV=kv0; Settings.Shooter.KA=ka0; Settings.Shooter.KP=kp0;
            PretendRobot p = new PretendRobot(1); p.wheel.inertia = inertia; p.wheel.rubNm = rub; p.wheel.dragNmPerRadS = drag;
            if (one) { p.unconfigure("RightShooter"); p.helper.powerPlugged = false; Settings.Names.SHOOTER_HELPER=""; } else Settings.Names.SHOOTER_HELPER="RightShooter";
            MotorSpec s = p.shooter.spec; int n = one ? 1 : 2; double rad = 2*Math.PI/60;
            double ks = rub * s.ohms / s.kt / n, kv = (s.ke + drag * s.ohms / s.kt / n) * rad, ka = inertia * rad * s.ohms / s.kt / n;
            Match m = new Match(p); p.place(-12.75, -45, 90); m.init(new ShooterTuner(), 0.3, null); m.start(); m.run(0.2, null); m.run(0.1, t -> m.pad1.a = true); m.run(0.1, t -> m.pad1.a = false); m.run(75, null);
            System.out.printf(Locale.US, "%d motor, inertia %.1fe-4 rub %.2f drag %.0e | real KS %.2f KV %.5f KA %.5f | got %.2f %.5f %.5f KP %.4f |", n, inertia*1e4, rub, drag, ks, kv, ka, Settings.Shooter.KS, Settings.Shooter.KV, Settings.Shooter.KA, Settings.Shooter.KP);
            for (String line : m.screen) for (String q : line.split("\n")) if (q.contains("make sense") || q.contains("Fits") || q.contains("Asked")) System.out.print("\n        " + q);
            System.out.println(); m.stop();
        }
    }
}
