package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.opmodes.*;
import org.firstinspires.ftc.teamcode.robot.*;
import org.firstinspires.ftc.teamcode.shared.*;
import java.io.File;
import java.util.*;

/** 115 seconds of driving around with B on while balls keep coming. java.sh tests.LongB seed [balls take this many joules] */
public final class LongB {
    public static void main(String[] a) throws Exception {
        Measured.file = File.createTempFile("measured", ".txt"); Measured.file.delete(); MatchMemory.forget();
        Settings.Shooter.KV = 0.00195; Settings.Shooter.KA = 0.00215; Settings.Counting.RPM_PER_BALL = Integer.getInteger("bite", 55); Settings.Counting.BITE_TO_COUNT = Double.parseDouble(System.getProperty("need", "0.6"));
        long seed = Long.parseLong(a[0]); Tele.scene(seed, true, -30, -50, 90, 0); PretendRobot p = Tele.p; Match m = Tele.m; Robot r = Tele.r; MainTeleOp op = Tele.op; if (a.length > 1) p.ballJoules = Double.parseDouble(a[1]);
        if (Boolean.getBoolean("tuned")) {      // the numbers "2 Shooter Tuner" would find
            MotorSpec ms = p.shooter.spec; double rad = 2 * Math.PI / 60; int n = 2;
            Settings.Shooter.KS = p.wheel.rubNm * ms.ohms / ms.kt / n; Settings.Shooter.KV = (ms.ke + p.wheel.dragNmPerRadS * ms.ohms / ms.kt / n) * rad; Settings.Shooter.KA = p.wheel.inertia * rad * ms.ohms / ms.kt / n;
            Settings.Shooter.COAST = Boolean.getBoolean("nocoast") ? 0 : (p.wheel.rubNm + p.wheel.dragNmPerRadS * 2700 * rad) / p.wheel.inertia / rad;
            if (seed == 1) System.out.printf("KS %.2f KV %.5f KA %.5f COAST %.0f, KS/KA %.0f%n", Settings.Shooter.KS, Settings.Shooter.KV, Settings.Shooter.KA, Settings.Shooter.COAST, Settings.Shooter.KS / Settings.Shooter.KA);
        }
        Tele.press(b -> m.pad1.b = b); Tele.press(b -> m.pad1.right_bumper = b);
        Random rnd = PretendRobot.random(seed + 100); double[] next = {1}, goal = {20, -50};
        int[] was = {0, 0, 0}; double[] at = {-1}; java.util.function.DoubleConsumer spy = t -> { if (!Boolean.getBoolean("spy")) return; if (t > Double.parseDouble(System.getProperty("from", "999")) && t < Double.parseDouble(System.getProperty("from", "999")) + 1) System.out.printf("   %.3f dip %.1f%% real speed %.1f volts %.2f fb %b drive %.2f counted %d%n", t, 100 * (double) Bot.get(r.intake, "dip"), p.intakeSpin.w, r.now.batteryVolts, r.isFeeding(), r.drive.getEffort(), r.balls.getOnBoard());
                if (p.pickedUp != was[0]) { if (at[0] > 0) System.out.printf("%.2f missed the ball from %.2f%n", t, at[0]); was[0] = p.pickedUp; at[0] = t; was[2]++; System.out.printf("%.2f in, on board %d (%d), intake %s %.0f%% power %.2f feeding %b gap%n", t, p.onBoard, r.balls.getOnBoard(), Bot.get(r.intake, "state"), 100 * (double) Bot.get(r.intake, "dip"), p.intake.power, r.isFeeding()); }
                if (r.balls.getTakenIn() != was[1]) { was[1] = r.balls.getTakenIn(); if (at[0] < 0) System.out.printf("%.2f counted a ball that isn't there%n", t); at[0] = -1; }
                if (at[0] > 0 && t - at[0] > 0.5) { System.out.printf("%.2f missed the ball from %.2f%n", t, at[0]); at[0] = -1; } };
        m.run(115, t -> { spy.accept(t); if (Math.hypot(goal[0] - p.chassis.x, goal[1] - p.chassis.y) < 8) { goal[0] = -(Math.signum(goal[0])) * (15 + 25 * rnd.nextDouble()); goal[1] = -60 + 18 * rnd.nextDouble(); }
            double d = Math.atan2(goal[1] - p.chassis.y, goal[0] - p.chassis.x) - p.chassis.h; m.pad1.left_stick_y = (float) (-0.35 * Math.cos(d)); m.pad1.left_stick_x = (float) (-0.4 * Math.sin(d));
            if (t > next[0]) { p.floor.clear(); p.floor.add(new double[]{p.chassis.x + 10 * Math.cos(p.chassis.h), p.chassis.y + 10 * Math.sin(p.chassis.h)}); next[0] = t + 0.4 + 1.2 * rnd.nextDouble(); } });
        System.out.printf("picked %d counted %d shot %d counted %d in %d five %d mode %s trim %.2f%n", p.pickedUp, r.balls.getTakenIn(), p.shot, r.balls.getShots(), p.hits, p.timesOverFour, Bot.get(op, "mode"), r.shooter.getWheel().getTrim());
        System.exit(0);
    }
}
