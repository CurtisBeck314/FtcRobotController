package tests;
import org.firstinspires.ftc.teamcode.aim.*; import org.firstinspires.ftc.teamcode.robot.*; import org.firstinspires.ftc.teamcode.shared.*;
/** Prints the wheel speed the smart aim wants at each distance, to fill in Settings.Shooter.DISTANCE_TABLE. Also times it. */
public final class AimTable {
    public static void main(String[] a) {
        long t0 = System.nanoTime(); Aimer aim = new Aimer(); long t1 = System.nanoTime(); long t2 = System.nanoTime();
        System.out.printf("build aimer %.0f ms%n", (t1 - t0) / 1e6);
        Snapshot s = new Snapshot(); s.poseGood = true; s.alliance = Alliance.RED; s.hiveUp = HiveSide.AUDIENCE; s.motion = Motion.STOPPED;
        for (double d = 20; d <= 110; d += 6) { s.pose = Pose.degrees(-12.75, -16.5 - d, 90); AimResult r = null; for (int i = 0; i < 5; i++) { s.time += 0.3; r = aim.solve(s); s.turretAngle = r.turretAngle; s.wheelRpm = r.wheelRpm; }
            System.out.printf("%.0f in: %s rpm %.0f (%.0f to %.0f) chance %.2f time %.2f %s%n", d, r.possible, r.wheelRpm, r.wheelRpmLow, r.wheelRpmHigh, r.chance, r.flightTime, r.why); }
        t0 = System.nanoTime(); for (int i = 0; i < 20000; i++) { s.time += 0.01; s.pose = Pose.degrees(-12.75 + 20 * Math.sin(i * .01), -60, 90); aim.solve(s); } System.out.printf("solve %.3f ms%n", (System.nanoTime() - t0) / 1e6 / 20000);
    }
}
