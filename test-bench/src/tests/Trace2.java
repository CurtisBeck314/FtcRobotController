package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.opmodes.*;
import org.firstinspires.ftc.teamcode.robot.*;
import org.firstinspires.ftc.teamcode.shared.*;
import java.util.*;
public final class Trace2 {
    static long SEED = 1;
    public static void main(String[] a) throws Exception {
        if (a.length > 2) SEED = Long.parseLong(a[2]); MatchMemory.forget(); Settings.Switches.SMART_AIM = true; Settings.Counting.RPM_PER_BALL = 65; double from = Double.parseDouble(a[0]), to = Double.parseDouble(a[1]);
        PretendRobot r = new PretendRobot(SEED); r.place(-20, -55, 0); r.onBoard = 4; r.weight = -1000; Match m = new Match(r);
        MainTeleOp op = new MainTeleOp(); m.init(op, 0.5, null); Robot rob = Bot.of(op);
        rob.position.moveTo(Pose.degrees(-20, -55, 0)); rob.balls.setOnBoard(4); rob.hive.carryOn(Alliance.RED, HiveSide.AUDIENCE, -1e6); m.tap(g -> { }, g -> { });
        m.start(); Random rnd = PretendRobot.random(SEED); double[] goal = {20, -50}; double[] next = {1.0}; double speed = 20;
        m.run(to, t -> {
            m.pad1.b = t > 0.05 && t < 0.15; m.pad1.right_bumper = t > 0.3 && t < 0.4;
            if (Math.hypot(goal[0] - r.chassis.x, goal[1] - r.chassis.y) < 8) { goal[0] = -(Math.signum(goal[0])) * (15 + 25 * rnd.nextDouble()); goal[1] = -60 + 18 * rnd.nextDouble(); }
            double d = Math.atan2(goal[1] - r.chassis.y, goal[0] - r.chassis.x) - r.chassis.h, v = speed / 75;
            m.pad1.left_stick_y = (float) (-v * Math.cos(d)); m.pad1.left_stick_x = (float) (-v * 1.25 * Math.sin(d)); m.pad1.right_stick_x = (float) (0.15 * Math.sin(t * 1.3));
            if (t > next[0] && r.onBoard < 4) { r.floor.clear(); r.floor.add(new double[]{r.chassis.x + 10 * Math.cos(r.chassis.h), r.chassis.y + 10 * Math.sin(r.chassis.h)}); next[0] = t + 0.8; }
            if (t > from) System.out.printf("%.3f true %.0f est %.0f hub %.0f target %.0f pow %.2f trim %.2f V %.1f miss %.0f board %d/%d shots %d/%d in %d/%d %s int %s chance %.2f %s %s%n", t, r.wheelRpm(), rob.now.wheelRpm, rob.now.wheelRawRpm, rob.now.wheelTargetRpm, rob.now.shooterPower, rob.shooter.getWheel().getTrim(), rob.now.batteryVolts, rob.shooter.getShotCounter().getMissing(), rob.balls.getOnBoard(), r.onBoard, rob.balls.getShots(), r.shot, rob.balls.getTakenIn(), r.pickedUp, rob.shooting.getState(), rob.intake.getState(), rob.plan.chance, rob.plan.reason, rob.didShoot() ? "SHOT" : "");
        });
    }
}
