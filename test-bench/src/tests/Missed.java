package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.opmodes.*;
import org.firstinspires.ftc.teamcode.robot.*;
import org.firstinspires.ftc.teamcode.shared.*;
import java.util.*;

/** Which shots does the counter miss while driving fast, and what was going on? ./java.sh tests.Missed 50 1 */
public final class Missed {
    public static void main(String[] a) throws Exception {
        double speed = Double.parseDouble(a[0]); long seed = Long.parseLong(a[1]); boolean print = a.length > 2;
        MatchMemory.forget(); Settings.Counting.RPM_PER_BALL = Double.parseDouble(System.getProperty("bite", "65")); if (System.getProperty("tuned") != null) { Settings.Shooter.KS = 0.618; Settings.Shooter.KV = 0.001956; Settings.Shooter.KA = 0.00204; }
        PretendRobot r = new PretendRobot(seed); r.place(-20, -55, 0); r.onBoard = 4; r.weight = -1000; Match m = new Match(r);
        MainTeleOp op = new MainTeleOp(); m.init(op, 0.5, null); Robot rob = Bot.of(op);
        rob.position.moveTo(Pose.degrees(-20, -55, 0)); rob.balls.setOnBoard(4); rob.hive.carryOn(Alliance.RED, HiveSide.AUDIENCE, -1e6);
        m.start(); Random rnd = PretendRobot.random(seed); double[] goal = {20, -50}; double[] next = {1.0}; int[] was = {0, 0}; List<double[]> shots = new ArrayList<>(); List<Double> counts = new ArrayList<>(); List<String> log = new ArrayList<>(); double[] feedOn = {0, 0}; double[] last = {0};
        m.run(25, t -> {
            m.pad1.b = t > 0.05 && t < 0.15; m.pad1.right_bumper = t > 0.3 && t < 0.4;
            if (Math.hypot(goal[0] - r.chassis.x, goal[1] - r.chassis.y) < 8) { goal[0] = -(Math.signum(goal[0])) * (15 + 25 * rnd.nextDouble()); goal[1] = -60 + 18 * rnd.nextDouble(); }
            double d = Math.atan2(goal[1] - r.chassis.y, goal[0] - r.chassis.x) - r.chassis.h, v = speed / 75;
            m.pad1.left_stick_y = (float) (-v * Math.cos(d)); m.pad1.left_stick_x = (float) (-v * 1.25 * Math.sin(d)); m.pad1.right_stick_x = (float) (0.15 * Math.sin(t * 1.3));
            if (t > next[0] && r.onBoard < 4) { r.floor.clear(); r.floor.add(new double[]{r.chassis.x + 10 * Math.cos(r.chassis.h), r.chassis.y + 10 * Math.sin(r.chassis.h)}); next[0] = t + 0.8; }
            boolean f = rob.isFeeding(); if (f != (feedOn[0] > 0)) { feedOn[0] = f ? 1 : 0; feedOn[1] = t; log.add(String.format("%.3f feed %s", t, f)); }
            if (r.shot > was[0]) { was[0] = r.shot; shots.add(new double[]{t, t - feedOn[1], feedOn[0], rob.now.wheelTargetRpm, r.wheelRpm(), t - last[0], rob.now.transferPower}); last[0] = t; log.add(String.format("%.3f BALL   feed %s for %.3f  target %.0f wheel %.0f power %.2f missing %.0f", t, f, t - feedOn[1], rob.now.wheelTargetRpm, r.wheelRpm(), rob.now.shooterPower, rob.shooter.getShotCounter().getMissing())); }
            if (rob.balls.getShots() > was[1]) { was[1] = rob.balls.getShots(); counts.add(t); log.add(String.format("%.3f count", t)); }
            if (print && r.shot > 0 && t - last[0] < 0.6) log.add(String.format("      %.3f missing %.0f target %.0f est %.0f real %.0f power %.2f can %s", t, rob.shooter.getShotCounter().getMissing(), rob.now.wheelTargetRpm, rob.now.wheelRpm, r.wheelRpm(), rob.now.shooterPower, f));
        });
        m.stop(); if (print) for (String s : log) System.out.println(s);
        System.out.println(speed + " in/s seed " + seed + ": " + r.shot + " shots, counted " + rob.balls.getShots());
    }
}
