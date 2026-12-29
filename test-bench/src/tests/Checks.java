package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.checks.*;
import org.firstinspires.ftc.teamcode.robot.*;
import org.firstinspires.ftc.teamcode.shared.*;
import org.firstinspires.ftc.teamcode.aim.*;
import java.io.File;
import java.util.*;

/** Runs every test program on the pretend robot, with the pretend robot built differently from what Settings says. */
public final class Checks {
    static boolean checkedByDefault = true;
    static Match m; static PretendRobot p;
    static void fresh(long seed) { boolean checked = Settings.Turret.CHECKED; MatchMemory.forget(); p = new PretendRobot(seed); if (!checkedByDefault) Settings.Turret.CHECKED = checked; m = new Match(p); p.place(-12.75, -45, 90); }
    static void tapA() { m.run(0.1, t -> m.pad1.a = true); m.run(0.1, t -> m.pad1.a = false); }
    static void tap(java.util.function.Consumer<Boolean> button) { m.run(0.1, t -> button.accept(true)); m.run(0.1, t -> button.accept(false)); }
    static void screen(String title) { System.out.println("--- " + title); for (String s : m.screen) System.out.println("   | " + s.replace("\n", "\n   | ")); if (!p.broken.isEmpty()) System.out.println("   RULES BROKEN " + p.broken); }

    public static void main(String[] a) throws Exception {
        Measured.file = File.createTempFile("measured", ".txt"); Measured.file.delete();
        String which = a.length > 0 ? a[0] : "all"; long seed = a.length > 1 ? Long.parseLong(a[1]) : 1;
        switch (which) {
            case "shooter": {
                fresh(seed); m.init(new ShooterTuner(), 0.3, null); m.start(); m.run(0.2, null); tapA(); m.run(20, null); screen("tuned"); m.stop(); m.run(0, null);
                // dead encoder, then backward encoder
                fresh(seed); p.shooter.encoderPlugged = p.helper.encoderPlugged = false; m.init(new ShooterTuner(), 0.3, null); m.start(); tapA(); m.run(3, null); screen("encoder unplugged"); System.out.println("   power now " + p.shooter.getPower()); m.stop();
                Measured.forgetAll(); fresh(seed); p.shooter.encoderBackward = true; m.init(new ShooterTuner(), 0.3, null); m.start(); m.run(0.2, null); tapA(); m.run(30, null); screen("encoder counts backward"); m.stop();
                break; }
            case "shots": {
                for (double j : new double[]{0.8, 1.2, 2.0}) {
                    Measured.forgetAll(); fresh(seed); p.ballJoules = j; Settings.Shooter.KV = 0.00195; Settings.Shooter.KA = 0.00215; m.init(new CountShots(), 0.3, null); m.start(); m.run(0.2, null);
                    for (int r = 0; r < 4; r++) { p.onBoard = 4; tapA(); m.run(8, null); if (p.onBoard > 0) System.out.println("   left over " + p.onBoard); }
                    screen("ball " + j + " J, real dip " + Math.round(Counts.dip(j))); m.stop();
                }
                break; }
            case "intake": {
                for (boolean enc : new boolean[]{true, false}) {
                    Measured.forgetAll(); fresh(seed); p.intake.encoderPlugged = enc; Random rnd = PretendRobot.random(seed); m.init(new CountIntake(), 0.3, null); m.start(); m.run(0.2, null);
                    for (int r = 0; r < 4; r++) { p.onBoard = 0; tapA(); m.run(0.8, null); for (int b = 0; b < 4; b++) { p.floor.add(new double[]{p.chassis.x, p.chassis.y + 10}); m.run(0.3 + 0.8 * rnd.nextDouble(), null); } m.run(0.5, null); tapA(); m.run(0.5, null); }
                    screen("encoder " + enc);
                    p.onBoard = 0; tap(b -> m.pad1.x = b); m.run(0.8, null); for (int b = 0; b < 7; b++) { p.floor.clear(); p.floor.add(new double[]{p.chassis.x, p.chassis.y + 10}); m.run(0.5, null); } screen("stop at four, really has " + p.onBoard); m.stop();
                }
                break; }
            case "position": {
                fresh(seed); p.place(0, 0, 0); p.pinpoint.podLeft = 5.5; p.pinpoint.podForward = -3.2; p.pinpoint.forwardBackward = true; p.pinpoint.headingDriftPerTurn = Math.toRadians(2);
                m.init(new PositionCheck(), 0.3, null); m.start(); m.run(0.2, null);
                for (int again = 0; again < 2; again++) { tapA(); m.run(1.5, t -> m.driveY(-0.8f)); m.driveY(0); m.run(0.5, null); tapA(); screen("forward, really at " + (int) p.chassis.x + "," + (int) p.chassis.y); }
                tap(b -> m.pad1.dpad_down = b); tapA(); m.run(1.5, t -> m.driveX(-0.8f)); m.driveX(0); m.run(0.5, null); tapA(); screen("left, really at " + (int) p.chassis.x + "," + (int) p.chassis.y);
                for (int again = 0; again < 2; again++) { if (again == 0) tap(b -> m.pad1.dpad_down = b); m.run(25, t -> m.pad1.a = !m.screen.toString().contains("wandered") || t - startOf < 1); m.pad1.a = false; m.run(0.5, null); screen("spin"); startOf = m.time(); m.screen.clear(); }
                tap(b -> m.pad1.dpad_down = b); double h0 = p.chassis.h; tapA(); m.run(40, t -> { double left = h0 + 6 * 2 * Math.PI - p.chassis.h; m.turnX(-Math.max(-0.7, Math.min(0.7, left * 1.0 + 0.25 * Math.signum(left)))); if (Math.abs(left) < 0.005) m.turnX(0); }); m.turnX(0); m.run(0.5, null); System.out.println("   really turned " + (p.chassis.h - h0) / 2 / Math.PI); tapA(); screen("turns");
                m.stop(); break; }
            case "drive": {
                fresh(seed); p.place(-30, -30, 30); m.init(new DriveCheck(), 0.3, null); m.start(); double x = p.chassis.x, y = p.chassis.y; double[] far = {0}; m.run(20, t -> { m.pad1.a = true; far[0] = Math.max(far[0], Math.hypot(p.chassis.x - x, p.chassis.y - y)); });
                screen("drive, went " + (int) far[0] + " in away, ended " + Math.round(Math.hypot(p.chassis.x - x, p.chassis.y - y)) + " in away"); m.stop(); break; }
            case "turret": {
                Settings.Names.TURRET_MOTOR = "turret";
                for (int kind = 0; kind < 3; kind++) {
                    Measured.forgetAll(); checkedByDefault = false; Settings.Turret.CHECKED = false; fresh(seed); p.turretLimit = Math.toRadians(130); if (kind == 1) Settings.Names.TURRET_MOTOR_REVERSED = true; if (kind == 2) p.turret.encoderPlugged = false;
                    m.init(new TurretCheck(), 0.3, null); m.start(); m.run(0.1, null);
                    hand(0.3); tapA(); hand(0.3 + Math.PI / 2); tapA(); hand(Math.toRadians(125)); tapA(); hand(Math.toRadians(-125)); tapA(); hand(0.35); tapA(); double[] top = {0}; m.run(14, t -> top[0] = Math.max(top[0], Math.abs(Math.toDegrees(p.turretAngle()))));
                    screen(new String[]{"normal", "REVERSED was wrong", "encoder unplugged"}[kind] + ", farthest it went " + (int) top[0] + ", now at " + Math.toDegrees(p.turretAngle() - 0.3) + ", power " + p.turret.getPower()); m.stop();
                }
                System.out.println("The next program: front is remembered as " + MatchMemory.turretFrontTicks); break; }
            case "tune": {
                Settings.Names.TURRET_MOTOR = "turret";      // the corner needs one
                double[][] robots = {{0.03, 62}, {-0.08, 60}, {0.10, 64}};
                Random made = PretendRobot.random(seed); if (seed > 1) for (double[] q : robots) { q[0] = 0.12 * made.nextGaussian(); q[1] = 62 + 2.5 * made.nextGaussian(); }
                for (double[] q : robots) {
                    Measured.forgetAll(); fresh(seed); p.weight = -1000; p.speedError = q[0]; p.launchDegrees = q[1]; Settings.Counting.RPM_PER_BALL = 75; m.init(new TuneShots(), 0.3, null); m.start(); m.run(0.1, null);
                    for (int far = 0; far < 2; far++) {
                        if (far == 0) p.place(-12.75, -61.4, 90); else { p.place(-61.4, -61.4, 90); tap(b -> m.pad1.y = b); }
                        for (int ball = 0; ball < 6; ball++) {
                            p.onBoard = Math.max(p.onBoard, 4); int before = p.shots.size(); tapA(); double limit = m.time() + 9; while (!m.says("WHAT DID IT DO") && m.time() < limit) m.run(0.1, null);
                            m.run(1, null); if (p.shots.size() == before) { System.out.println("   no ball!"); tap(b -> m.pad1.dpad_left = b); continue; }
                            double[] s = p.shots.get(before); if (p.shots.size() > before + 1) two++;
                            if (s[4] == 1) tap(b -> m.pad1.dpad_right = b); else if (s[3] > 6 && s[3] < 90) tap(b -> m.pad1.dpad_up = b); else tap(b -> m.pad1.dpad_down = b);
                        }
                    }
                    tap(b -> m.pad1.start = b); m.run(0.3, null); screen(String.format("really %.4f per RPM and %.0f degrees", 0.085 * (1 + q[0]), q[1])); m.stop();
                    Hive h = new Hive(Alliance.RED, HiveSide.AUDIENCE); StringBuilder hits = new StringBuilder("   with the tuned table: ");
                    for (double d : new double[]{42, 45, 50, 55, 60, 66, 72}) { int n = 0; BallFlight f = new BallFlight(); Random rr = PretendRobot.random(5); double rpm = 0; double[][] tb = Settings.Shooter.DISTANCE_TABLE; for (int i = 1; i < tb.length; i++) if (d >= tb[i - 1][0] && d <= tb[i][0]) rpm = tb[i - 1][1] + (d - tb[i - 1][0]) / (tb[i][0] - tb[i - 1][0]) * (tb[i][1] - tb[i - 1][1]);
                        for (int k = 0; k < 200; k++) { double up = Math.toRadians(q[1] + rr.nextGaussian()), sp = 0.085 * (1 + q[0]) * (1 + 0.012 * rr.nextGaussian()) * rpm; if (f.fly(h.x, -16.5 - d + 4, 15, 0, sp * Math.cos(up), sp * Math.sin(up), h) && Hive.fits(f.right, f.up, 1.4)) n++; } hits.append(String.format("%.0f in %d%%, ", d, n / 2)); }
                    for (int c = 0; c < 2; c++) { int n = 0; BallFlight f = new BallFlight(); Random rr = PretendRobot.random(5); double[] at = {c == 0 ? -12.75 : -61.4, -61.4}, shot = c == 0 ? Settings.Spots.STRAIGHT : Settings.Spots.HIVE_ON_RIGHT; double way = Math.PI / 2 + Math.toRadians(shot[1]);
                        for (int k = 0; k < 200; k++) { double up = Math.toRadians(q[1] + rr.nextGaussian()), sp = 0.085 * (1 + q[0]) * (1 + 0.012 * rr.nextGaussian()) * shot[0], w = way + Math.toRadians(rr.nextGaussian()); if (f.fly(at[0] + 4 * Math.cos(w), at[1] + 4 * Math.sin(w), 15, sp * Math.cos(up) * Math.cos(w), sp * Math.cos(up) * Math.sin(w), sp * Math.sin(up), h) && Hive.fits(f.right, f.up, 1.4)) n++; } hits.append(c == 0 ? "WALL " : "CORNER ").append(n / 2).append("%  "); }
                    System.out.println(hits + "   (two balls came out " + two + " times)"); two = 0;
                }
                break; }
            case "motors": { fresh(seed); m.init(new MotorCheck(), 0.3, null); m.start(); for (int k = 0; k < 9; k++) { m.run(0.8, t -> m.pad1.a = true); m.pad1.a = false; m.run(0.6, null); tap(b -> m.pad1.dpad_down = b); } screen("motor check"); m.stop(); break; }
            case "numbers": {
                fresh(seed); Measured.set("Shooter.KS", 0.77); Measured.set("Spots.STRAIGHT[1]", 3); Measured.set("Shooter.DISTANCE_TABLE[2][1]", 2222); Measured.set("Aim.launchAngle", 1.1); Measured.set("Turret.CHECKED", true); System.out.println(new String(java.nio.file.Files.readAllBytes(Measured.file.toPath())));
                m.init(new MeasuredNumbers(), 0.3, null); m.start(); m.run(0.5, null); screen("list"); m.op.resetRuntime(); break; }
        }
        for (String s : Measured.list()) System.out.println("saved: " + s);
        if (!Measured.getProblem().isEmpty()) System.out.println("PROBLEM " + Measured.getProblem());
    }
    static double startOf = 0; static int two = 0;
    static void hand(double radians) { p.turretSpin.a = radians * 5.592; p.turretSpin.w = 0; m.run(0.2, null); p.turretSpin.a = radians * 5.592; p.turretSpin.w = 0; }
}
