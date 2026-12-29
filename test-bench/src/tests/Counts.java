package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.opmodes.*;
import org.firstinspires.ftc.teamcode.robot.*;
import org.firstinspires.ftc.teamcode.shared.*;
import java.util.*;

/** How often are the counters right? Drives over balls and shoots them with the real Robot class, many times. */
public final class Counts {
    static int[] run(long seed, double joules, double gap, boolean intakeEncoder, boolean verbose) {
        MatchMemory.forget(); Settings.Counting.RPM_PER_BALL = BITE * dip(joules); Settings.Counting.FORGIVE_SECONDS = FORGIVE; Settings.Shooter.SMOOTH = SMOOTH; Settings.Shooter.KV = 0.001946 * KVX; Settings.Shooter.KA = 0.002178 * KAX; Settings.Shooter.KS = 0.4; 
        PretendRobot p = new PretendRobot(seed); p.ballJoules = joules; p.feedGapSeconds = gap; p.place(-12.75, -60, 90);
        p.intake.encoderPlugged = intakeEncoder;
        Random rnd = PretendRobot.random(seed); Robot r = new Robot(p.map, "Test"); r.startMatch(Alliance.RED, Pose.degrees(-12.75, -60, 90), 0);
        double t0 = p.world.t; while (p.world.t < t0 + 0.6) { r.look(); p.world.advance(0.005); }
        int wrongIn = 0, wrongOut = 0, balls = 0, over = 0;
        for (int round = 0; round < 5; round++) {
            // pick up four (or offer five) at random spacing by dropping them in front of the intake
            double next = p.world.t + 0.6, startIn = r.balls.getTakenIn(), trueIn = p.pickedUp; int offered = 0; t0 = p.world.t;
            while (p.world.t < t0 + 5) {
                if (offered < 5 && p.world.t > next) { p.floor.clear(); p.floor.add(new double[]{p.chassis.x + 10 * Math.cos(p.chassis.h), p.chassis.y + 10 * Math.sin(p.chassis.h)}); offered++; next += Double.parseDouble(System.getProperty("apart", "0.45")) + 0.5 * rnd.nextDouble(); }
                r.look(); r.drivePowers(0, 0, 0); r.askIntake(Intake.Ask.IN); r.aim(r.plan); r.stopShooting(); r.act(); p.world.advance(0.001);
            }
            p.floor.clear();
            wrongIn += Math.abs((int) (r.balls.getTakenIn() - startIn) - (int) (p.pickedUp - trueIn)); balls += p.pickedUp - trueIn; if (p.onBoard > 4) over++;
            int shot0 = p.shot, count0 = r.balls.getShots(); t0 = p.world.t;
            while (p.world.t < t0 + 3.5) { r.look(); r.drivePowers(0, 0, 0); r.askIntake(Intake.Ask.OFF); r.shoot(Shooting.Style.FAST); r.act(); p.world.advance(0.001); }
            wrongOut += Math.abs((r.balls.getShots() - count0) - (p.shot - shot0));
            if (verbose) System.out.printf("   round %d: picked up %d counted %d | shot %d counted %d%n", round, p.pickedUp - (int) trueIn, r.balls.getTakenIn() - (int) startIn, p.shot - shot0, r.balls.getShots() - count0);
        }
        return new int[]{wrongIn, wrongOut, balls, over};
    }
    static double BITE = 1, KVX = 1, KAX = 1, FORGIVE = 0.3, SMOOTH = 0.03;
    public static void main(String[] a) {
        if (a.length > 0) BITE = Double.parseDouble(a[0]); if (a.length > 2) { KVX = Double.parseDouble(a[1]); KAX = Double.parseDouble(a[2]); } if (a.length > 3) FORGIVE = Double.parseDouble(a[3]); if (a.length > 4) SMOOTH = Double.parseDouble(a[4]); if (a.length > 5) Settings.Counting.BITE_TO_COUNT = Double.parseDouble(a[5]); if (a.length > 6) Settings.Shooter.TRIM_SECONDS = Double.parseDouble(a[6]); int seeds = a.length > 7 ? Integer.parseInt(a[7]) : 12;
        for (boolean enc : a.length > 7 ? new boolean[]{true} : new boolean[]{true, false}) for (double j : new double[]{0.8, 1.2, 2.0}) for (double gap : new double[]{0.12, 0.2, 0.3}) {
            int in = 0, out = 0, n = 0, over = 0; for (int s = 1; s <= seeds; s++) { int[] q = run(s, j, gap, enc, false); in += q[0]; out += q[1]; n += q[2]; over += q[3]; }
            System.out.printf("intake by %-7s ball %.1f J (dip %.0f RPM) gap %.2f s: intake count %.1f%% wrong, shot count %.1f%% wrong, of %d balls. Ended with 5 on board %d times %n", enc ? "speed" : "current", j, dip(j), gap, 100.0 * in / n, 100.0 * out / n, n, over);
        }
    }
    static double dip(double j) { double w = 2900 * 2 * Math.PI / 60, e = 0.5 * 5e-4 * w * w - j * (2900.0 * 2900 / 9e6); return (w - Math.sqrt(2 * e / 5e-4)) * 60 / 2 / Math.PI; }
}
