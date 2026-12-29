package tests;
import bench.*; import org.firstinspires.ftc.teamcode.Settings; import org.firstinspires.ftc.teamcode.robot.*; import org.firstinspires.ftc.teamcode.shared.*; import org.firstinspires.ftc.teamcode.opmodes.*;
/** Prints what the robot is thinking during one scene. */
public final class Watch {
    static void line() { Snapshot n = Tele.r.now; PretendRobot p = Tele.p; System.out.printf("%.2f %s true(%.1f,%.1f,%.0f) thinks %s wheel %.0f/%.0f tur %.0f/%.0f out %.0f chance %.2f %s | %s %s | balls %d/%d shots %d/%d in %d hive %s%n", Tele.m.time(), Tele.mode(), p.chassis.x, p.chassis.y, Math.toDegrees(p.chassis.h), n.pose, n.wheelRpm, n.wheelTargetRpm, Math.toDegrees(n.turretAngle), Math.toDegrees(n.turretTarget), Math.toDegrees(Tele.r.turret.getOutOfReach()), Tele.r.plan.chance, Tele.r.plan.reason, Tele.r.shooting.getState(), Tele.r.shooting.getNote(), n.ballsOnBoard, p.onBoard, n.shotsCounted, p.shot, p.hits, n.hiveUp); }
    public static void main(String[] a) throws Exception {
        Settings.Shooter.KV = 0.00195; Settings.Shooter.KA = 0.00215; Settings.Counting.RPM_PER_BALL = 65;
        if (a[0].equals("noturret")) { Settings.Names.TURRET_MOTOR = "turret"; Tele.scene(26, true, -30, -50, 90, 4); Settings.Turret.CHECKED = false; Tele.m.stop(); Tele.p.world.advance(1); Tele.p.turretSpin.a = Tele.p.turretSpin.w = 0; Tele.begin(new MainTeleOp()); Tele.press(b -> Tele.m.pad1.a = b); for (int i = 0; i < 40; i++) { Tele.m.run(0.15, null); line(); } }
        if (a[0].equals("tip")) { Tele.scene(24, true, -20, -58, 90, 4); Tele.p.weight = 6; Tele.r.hive.carryOn(Alliance.RED, HiveSide.AUDIENCE, 6); Tele.press(b -> Tele.m.pad1.x = b); for (int i = 0; i < 25; i++) { Tele.m.run(0.15, null); line(); } }
        if (a[0].equals("nospeed")) { Settings.Switches.SHOOTER_SPEED_CONTROL = false; Tele.scene(25, true, -12.75, -60, 90, 4); Tele.press(b -> Tele.m.pad1.x = b); for (int i = 0; i < 40; i++) { Tele.m.run(0.15, null); if (i % 2 == 0) { line(); System.out.println("     real wheel " + Tele.p.wheelRpm() + " power " + Tele.p.shooter.getPower() + " volts " + Tele.r.now.batteryVolts); } } }
        if (a[0].equals("long")) { java.util.Random rnd = PretendRobot.random(Integer.parseInt(a[1])); Tele.scene(28, true, -30, -50, 90, 0); PretendRobot p = Tele.p; Match m = Tele.m; Robot r = Tele.r; double[] next = {1, 0, 0}; double[] goal = {20, -50}; int[] was = {0, 0, 0, 0, 0}; double[] on = {0, 1, 0, 0}; Tele.press(b -> m.pad1.b = b); Tele.press(b -> m.pad1.right_bumper = b);
            StringBuilder log = new StringBuilder();
            m.run(115, t -> { if (Math.hypot(goal[0] - p.chassis.x, goal[1] - p.chassis.y) < 8) { goal[0] = -(Math.signum(goal[0])) * (15 + 25 * rnd.nextDouble()); goal[1] = -60 + 18 * rnd.nextDouble(); }
                double d = Math.atan2(goal[1] - p.chassis.y, goal[0] - p.chassis.x) - p.chassis.h; m.driveY((-0.35 * Math.cos(d))); m.driveX((-0.4 * Math.sin(d)));
                if (t > next[0]) { p.floor.clear(); p.floor.add(new double[]{p.chassis.x + 10 * Math.cos(p.chassis.h), p.chassis.y + 10 * Math.sin(p.chassis.h)}); next[0] = t + 0.4 + 1.2 * rnd.nextDouble(); }
                boolean in = r.intake.getState() == Intake.State.IN; if (!in) { on[0] = t; on[1] = 0; on[2] = r.intake.getSpeed(); on[3] = p.pickedUp; } else if (on[1] == 0 && r.intake.getSpeed() > 0.92 * 2600) { on[1] = 1; System.out.printf("spinup from %.0f took %.3f with %.0f balls, %.1f V%n", on[2], t - on[0], p.pickedUp - on[3], r.now.batteryVolts); }
                if (r.balls.getTakenIn() != was[0]) { log.append(String.format("%.2f counted in  (bump %.2f)%n", t, r.intake.getBump())); was[0] = r.balls.getTakenIn(); }
                if (p.pickedUp != was[1]) { log.append(String.format("%.2f REALLY in   intake %s speed %.0f feeding %b onboard %d%n", t, r.intake.getState(), r.intake.getSpeed(), r.isFeeding(), p.onBoard)); was[1] = p.pickedUp; }
                if (r.balls.getShots() != was[2]) { log.append(String.format("%.2f counted shot, thinks %d%n", t, r.balls.getOnBoard())); was[2] = r.balls.getShots(); }
                if (p.shot != was[3]) { log.append(String.format("%.2f REALLY shot, has %d%n", t, p.onBoard)); was[3] = p.shot; }
                if (p.timesOverFour != was[4]) { log.append(String.format("%.2f FIVE ON BOARD, thinks %d%n", t, r.balls.getOnBoard())); was[4] = p.timesOverFour; } });
            System.out.println(log); System.out.printf("picked up %d (counted %d), shot %d (counted %d), %d in, five on board %d times%n", p.pickedUp, r.balls.getTakenIn(), p.shot, r.balls.getShots(), p.hits, p.timesOverFour); return; }
        for (double[] s : Tele.p.shots) System.out.printf("  shot at %.2f rpm %.0f came in %.1f right, %.1f up: %s%n", s[0] - Tele.m.startedAt, s[1], s[2], s[3], s[4] > 0 ? "IN" : "miss");
    }
}
