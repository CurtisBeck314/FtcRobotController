package tests;
import java.io.File;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.aim.AimSettings;
import org.firstinspires.ftc.teamcode.robot.Measured;

/** Measured numbers have to survive a battery swap. "save" is before, "load" is after, in a new Java. */
public final class Restart {
    public static void main(String[] a) {
        Measured.file = new File(a[1]);
        if (a[0].equals("save")) {
            Measured.rememberCode(); Settings.Shooter.KP = 0.05;        // somebody plays with the live page first
            Measured.set("Aim.launchAngle", 1.1); Measured.set("Shooter.KP", 0.044); Measured.set("Shooter.DISTANCE_TABLE[2][1]", 2222); Measured.set("Turret.CHECKED", true); Measured.set("Spots.STRAIGHT[0]", 2345.678);
        } else {
            Measured.load(); boolean ok = AimSettings.launchAngle == 1.1 && Settings.Shooter.KP == 0.044 && Settings.Shooter.DISTANCE_TABLE[2][1] == 2222 && Settings.Turret.CHECKED && Settings.Spots.STRAIGHT[0] == 2345.678 && Measured.count() == 5;
            System.out.println((ok ? "PASS  " : "FAIL  ") + "Measured numbers come back after a restart   (" + Measured.count() + " of 5) " + Measured.getProblem());
        }
    }
}
