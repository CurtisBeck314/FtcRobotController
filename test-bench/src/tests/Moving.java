package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.opmodes.*;
import org.firstinspires.ftc.teamcode.robot.*;
import org.firstinspires.ftc.teamcode.shared.*;
import java.util.*;

/** Drives around with B on, picking up balls and shooting, and counts how many go in. Compares the two ways to aim. */
public final class Moving {
    static double[] run(long seed, boolean smart, double speed, double seconds) throws Exception {
        MatchMemory.forget(); Settings.Switches.SMART_AIM = smart; Settings.Counting.RPM_PER_BALL = 65;
        PretendRobot r = new PretendRobot(seed); r.place(-20, -55, 0); r.onBoard = 4; r.weight = -1000; Match m = new Match(r);
        MainTeleOp op = new MainTeleOp(); m.init(op, 0.5, null); Robot rob = Bot.of(op);
        rob.position.moveTo(Pose.degrees(-20, -55, 0)); rob.balls.setOnBoard(4); rob.hive.carryOn(Alliance.RED, HiveSide.AUDIENCE, -1e6); m.tap(g -> { }, g -> { });
        m.start(); Random rnd = PretendRobot.random(seed); double[] goal = {20, -50}; double[] next = {1.0};
        m.run(seconds, t -> {
            m.pad1.b = t > 0.05 && t < 0.15; m.pad1.right_bumper = t > 0.3 && t < 0.4;
            // drive back and forth in front of the hive, wandering
            if (Math.hypot(goal[0] - r.chassis.x, goal[1] - r.chassis.y) < 8) { goal[0] = -(Math.signum(goal[0])) * (15 + 25 * rnd.nextDouble()); goal[1] = -60 + 18 * rnd.nextDouble(); }
            double d = Math.atan2(goal[1] - r.chassis.y, goal[0] - r.chassis.x) - r.chassis.h, v = speed / 75;
            m.pad1.left_stick_y = (float) (-v * Math.cos(d)); m.pad1.left_stick_x = (float) (-v * 1.25 * Math.sin(d)); m.pad1.right_stick_x = (float) (0.15 * Math.sin(t * 1.3));
            if (t > next[0] && r.onBoard < 4) { r.floor.clear(); r.floor.add(new double[]{r.chassis.x + 10 * Math.cos(r.chassis.h), r.chassis.y + 10 * Math.sin(r.chassis.h)}); next[0] = t + 0.8; }
        });
        m.stop(); return new double[]{r.shot, r.hits, Math.abs(rob.balls.getShots() - r.shot), r.timesOverFour, m.averageLoop(), Math.abs(rob.balls.getTakenIn() - r.pickedUp)};
    }
    public static void main(String[] a) throws Exception {
        if (a.length > 0) Settings.Counting.BITE_TO_COUNT = Double.parseDouble(a[0]); if (a.length > 1) Settings.Counting.FORGIVE_SECONDS = Double.parseDouble(a[1]); if (a.length > 2) { Settings.Shooter.KV = 0.00195; Settings.Shooter.KA = 0.00215; }
        for (double speed : new double[]{0.01, 20, 35, 50}) for (boolean smart : new boolean[]{false, true}) {
            double[] s = new double[6]; int n = 5; for (int i = 1; i <= n; i++) { double[] q = run(i, smart, speed, 25); for (int k = 0; k < 6; k++) s[k] += q[k]; }
            System.out.printf("driving %2.0f in/s, %s aim: %.0f shots, %.0f%% in, %.1f in per minute. Shot count off by %.0f, intake count off by %.0f, five on board %.0f times, loop %.1f ms%n", speed, smart ? "smart " : "simple", s[0], 100 * s[1] / Math.max(1, s[0]), s[1] / n / 25 * 60, s[2], s[5], s[3], s[4] / n);
        }
    }
}
