package tests;
import bench.*;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.aim.*;
import org.firstinspires.ftc.teamcode.checks.*;
import org.firstinspires.ftc.teamcode.opmodes.*;
import org.firstinspires.ftc.teamcode.robot.*;
import org.firstinspires.ftc.teamcode.shared.*;
import java.io.File;
import java.util.*;

/** A whole first day on one robot. java.sh tests.Day robot file step step step...   Every run is one time the robot is on. */
public final class Day {
    static PretendRobot p; static Match m; static int kind; static long seed; static Random luck; static int bad = 0;
    static String f(String s, Object... a) { return String.format(Locale.US, s, a); }
    static void say(String s) { System.out.println(s); }
    static void check(String what, boolean ok, String more) { if (!ok) bad++; say((ok ? "  ok   " : "  BAD  ") + what + "   (" + more + ")"); }
    static void screen(String title) { say("--- " + title + f("   [%.1f s]", m.time())); for (String s : m.screen) say("   | " + s.replace("\n", "\n   | ")); rules(); }
    static void rules() { if (!p.broken.isEmpty()) { bad++; say("   RULES BROKEN " + p.broken); p.broken.clear(); } }
    static void tap(java.util.function.Consumer<Boolean> b) { m.run(0.1, t -> b.accept(true)); b.accept(false); m.run(0.12, null); }
    static void tapA() { tap(b -> m.pad1.a = b); }

    // ---- three robots
    static double restVolts; static int spyAt;
    static void build() {
        if (kind != 0) Settings.Names.TURRET_MOTOR = "turret";      // robot 0 is the real one, and it has no turret motor
        p = new PretendRobot(seed * 10 + kind); Settings.Turret.CHECKED = Settings.Position.CHECKED = false;
        luck = PretendRobot.random(seed * 100 + kind); restVolts = 13.2;
        if (kind == 1) {        // turret on a 5.2 motor and a big ring, wired the other way. Light balls, fast shooter, flat. Forward pod and shooter encoder reversed
            gear(5.2, 10); p.turret.mounted = -1; p.turretLimit = Math.toRadians(150);
            p.pinpoint.podLeft = 5.5; p.pinpoint.podForward = -3.2; p.pinpoint.forwardBackward = true; p.pinpoint.sidewaysBackward = false; p.pinpoint.headingDriftPerTurn = Math.toRadians(1.5);
            p.speedError = 0.09; p.launchDegrees = 58; p.wheel.inertia = 9e-4; p.ballJoules = 0.8; p.world.battery.ohms = 0.15;
            p.shooter.encoderBackward = !Boolean.getBoolean("straight");
        } else if (kind == 2) { // slow strong turret, much farther left than right. Heavy balls, heavy wheel. Sideways pod reversed. Shooter motors wired backward
            gear(26.9, 6); p.turretLimit = Math.toRadians(175); p.turretLimitRight = Math.toRadians(80); p.turret.spec = MotorSpec.goBilda(26.9);
            p.pinpoint.podLeft = -4; p.pinpoint.podForward = 6; p.pinpoint.sidewaysBackward = true; p.pinpoint.headingDriftPerTurn = Math.toRadians(-1);
            p.speedError = -0.10; p.launchDegrees = 65; p.wheel.inertia = 1.6e-3; p.wheel.rubNm = 0.02; p.ballJoules = 2.2; p.world.battery.ohms = 0.13; p.chassis.mass = 16;
            p.shooter.mounted = p.helper.mounted = -1; p.exitHeight = 14;
        } else if (kind == 3) { // little travel, one shooter motor, no encoder wire on the intake, drive motors all the other way around, two hubs
            gear(19.2, 4); p.turretLimit = Math.toRadians(65); p.turret.mounted = -1;
            p.pinpoint.podLeft = 7; p.pinpoint.podForward = 2; p.pinpoint.forwardBackward = p.pinpoint.sidewaysBackward = true;
            p.speedError = 0.03; p.launchDegrees = 63; p.wheel.inertia = 4e-4; p.ballJoules = 1.2; p.unconfigure("RightShooter"); p.helper.powerPlugged = false; p.intake.encoderPlugged = false;
            for (FakeMotor q : new FakeMotor[]{p.lf, p.lb, p.rf, p.rb}) q.mounted = -q.mounted; p.chassis.mass = 11;
        }                       // and robot 0 is the one Settings.java describes
        p.world.battery.restVolts = restVolts; m = new Match(p);
    }
    static void gear(double motor, double ring) { p.turretGear = ring; p.turret.spec = MotorSpec.goBilda(motor); p.turretSpin.inertia = 0.03 / (ring * ring) + 2e-5 * motor * motor / 20; }
    /** What the student typed into Settings.java after 1 Motor Check. */
    static void typedCode() {
        if (kind == 2) Settings.Names.SHOOTER_REVERSED = Settings.Names.SHOOTER_HELPER_REVERSED = true;
        if (kind == 3) { Settings.Names.SHOOTER_HELPER = ""; Settings.Names.LEFT_FRONT_REVERSED = Settings.Names.LEFT_BACK_REVERSED = false; Settings.Names.RIGHT_FRONT_REVERSED = Settings.Names.RIGHT_BACK_REVERSED = true; }
    }

    // ---- hands
    static void hand(double degrees) { double from = p.turretSpin.a, to = Math.toRadians(degrees) * p.turretGear; for (int i = 1; i <= 25; i++) { p.turretSpin.a = from + (to - from) * i / 25; p.turretSpin.w = 0; m.run(0.03, null); } m.run(0.1, null); p.turretSpin.a = to; p.turretSpin.w = 0; }
    /** Between programs, somebody picks the robot up and puts it here. */
    static void carry(double x, double y, double deg) { p.place(x, y, deg); p.world.advance(3); }
    static void restart() { say("\n######## Restart Robot"); p.world.advance(4); for (FakeMotor q : p.all) q.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER); for (FakeMotor q : p.all) q.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); }
    static void begin(com.qualcomm.robotcore.eventloop.opmode.OpMode op, String name) { say("\n================ " + name); m.pad1.a = false; m.init(op, 0.6, null); screen(name + ", INIT"); m.start(); m.run(0.3, null); }
    static void end() { m.stop(); rules(); p.world.advance(1); p.broken.clear(); }

    // ---- the steps
    static void motors() {
        begin(new MotorCheck(), "1 Motor Check");
        for (int k = 0; k < p.all.size(); k++) { double[] w = new double[6]; m.run(0.8, t -> m.pad1.a = true); for (int q = 0; q < 4; q++) w[q] = p.chassis.wheels[q].speed(); w[4] = p.wheelRpm(); w[5] = Math.toDegrees(p.turretAngle()); for (String s : m.screen) if (s.startsWith("> ")) say(s + f("  wheels lf %.0f lb %.0f rf %.0f rb %.0f shooter %.0f turret %.0f", w[0], w[1], w[2], w[3], w[4], w[5])); m.pad1.a = false; m.run(0.8, null); tap(b -> m.pad1.dpad_down = b); }
        screen("all motors"); end(); p.turretSpin.a = 0;
    }
    static double[] realShooter() { MotorSpec s = p.shooter.spec; double rad = 2 * Math.PI / 60; int n = p.helper.powerPlugged ? 2 : 1; return new double[]{p.wheel.rubNm * s.ohms / s.kt / n, (s.ke + p.wheel.dragNmPerRadS * s.ohms / s.kt / n) * rad, p.wheel.inertia * rad * s.ohms / s.kt / n}; }
    static void tuner() {
        begin(new ShooterTuner(), "2 Shooter Tuner"); tapA(); m.runUntil(90, () -> m.says("A = start")); screen("2 Shooter Tuner, done");
        double[] k = realShooter(); check("shooter numbers", Math.abs(Settings.Shooter.KV / k[1] - 1) < 0.03 && Math.abs(Settings.Shooter.KA / k[2] - 1) < 0.15, f("real KS %.2f KV %.5f KA %.5f", k[0], k[1], k[2])); end();
    }
    static void shots() {
        carry(-12.75, -45, 90); begin(new CountShots(), "3 Count Shots"); int wrong = 0;
        for (int round = 0; round < 5 && !(round >= 3 && !m.says("do at least")); round++) { p.onBoard = 4; int was = p.shot; tapA(); m.run(1, null); m.runUntil(12, () -> m.says("A (cross) = shoot")); say("   shot " + (p.shot - was) + ", " + String.join(" / ", m.screen).replace("\n", " ")); if (!m.says("counted 4")) wrong++; }
        screen("3 Count Shots, done"); double w = Settings.Spots.STRAIGHT[0] * 2 * Math.PI / 60, dip = (w - Math.sqrt(w * w - 2 * p.ballJoules * Math.pow(Settings.Spots.STRAIGHT[0], 2) / 9e6 / p.wheel.inertia)) * 60 / 2 / Math.PI; check("bite", Settings.Counting.RPM_PER_BALL < dip * 1.3 && Settings.Counting.RPM_PER_BALL > dip * 0.4, f("real bite about %.0f", dip)); end();
    }
    static void feed() { p.floor.clear(); p.floor.add(new double[]{p.chassis.x + 10 * Math.cos(p.chassis.h), p.chassis.y + 10 * Math.sin(p.chassis.h)}); }
    static void intake() {
        p.onBoard = 0; begin(new CountIntake(), "4 Count Intake");
        for (int round = 0; round < 3; round++) { p.onBoard = 0; tapA(); m.run(1.0, null); for (int b = 0; b < 4; b++) { feed(); m.run(0.5 + 0.8 * luck.nextDouble(), null); } tapA(); m.run(0.3, null); say("   took " + p.onBoard + ", " + String.join(" / ", m.screen).replace("\n", " ")); }
        p.onBoard = 0; tap(b -> m.pad1.x = b); m.run(0.8, null); for (int b = 0; b < 7 && !m.says("Counted four"); b++) { feed(); m.run(0.7, null); } p.floor.clear(); screen("4 Count Intake, X"); check("stops at four", p.onBoard == 4, "really has " + p.onBoard); end(); p.onBoard = 0;
    }
    static void straight(boolean left, double inches) { double x = p.chassis.x, y = p.chassis.y, h = p.chassis.h; m.runUntil(0.02, () -> false); double end = p.world.t + 8; while (Math.hypot(p.chassis.x - x, p.chassis.y - y) < inches && p.world.t < end) m.run(0.02, t -> { double turn = Pose.wrap(h - p.chassis.h); m.turnX((-2 * turn)); if (left) m.driveX(-0.9f); else m.driveY(-0.9f); }); letGo(); m.run(0.6, null); }
    /** Do parts 1 and 2 the way the screen says. */
    static void part12(boolean left) {
        for (int again = 0; again < 4; again++) { tapA(); straight(left, 24); tapA(); String s = m.screen.get(m.screen.size() - 1); say("   " + (left ? "LEFT: " : "FORWARD: ") + String.join(" / ", m.screen)); if (m.says("GOOD.")) return; carry(p.chassis.x, p.chassis.y - 0, Math.toDegrees(p.chassis.h)); }
        check("part 1 or 2 says GOOD", false, "");
    }
    static void position() {
        carry(0, 0, 0); begin(new PositionCheck(), "5 Position Check"); part12(false); tap(b -> m.pad1.dpad_down = b); part12(true); tap(b -> m.pad1.dpad_down = b);
        for (int twice = 0; twice < 2; twice++) { double t0 = m.time(); m.run(40, t -> { boolean done = t - t0 > 1 && !m.says("Keep holding A"); m.pad1.a = !done; if (done) spun = true; }); m.pad1.a = false; m.run(0.3, null); screen("SPIN " + (twice + 1)); }
        check("pods", Math.abs(Settings.Position.FORWARD_POD_LEFT_MM - p.pinpoint.podLeft * 25.4) < 6 && Math.abs(Settings.Position.SIDEWAYS_POD_FORWARD_MM - p.pinpoint.podForward * 25.4) < 6, f("real %.0f and %.0f", p.pinpoint.podLeft * 25.4, p.pinpoint.podForward * 25.4));
        tap(b -> m.pad1.dpad_down = b); double h0 = p.chassis.h; tapA(); m.run(30, t -> { double left = h0 + 5 * 2 * Math.PI - p.chassis.h; m.turnX(-Math.max(-0.8, Math.min(0.8, left * 1.0 + 0.25 * Math.signum(left)))); if (Math.abs(left) < 0.005) m.turnX(0); }); m.turnX(0); m.run(0.3, null); p.chassis.h = h0 + 5 * 2 * Math.PI + Math.toRadians(0.4) * luck.nextGaussian(); m.run(0.1, null); tapA(); screen("TURNS");
        double real = 1 / (1 + p.pinpoint.headingDriftPerTurn / 2 / Math.PI); check("yaw scale", Math.abs(Settings.Position.YAW_SCALE / real - 1) < 0.001, f("real %.5f", real));
        tap(b -> m.pad1.dpad_down = b); double x0 = p.chassis.x, y0 = p.chassis.y, hh = p.chassis.h; tapA(); goal = new double[]{x0, y0}; m.run(50, t -> { if (Math.hypot(goal[0] - p.chassis.x, goal[1] - p.chassis.y) < 4) goal = new double[]{-40 + 80 * luck.nextDouble(), -40 + 80 * luck.nextDouble(), 360 * luck.nextDouble()}; steer(goal[0], goal[1], goal.length > 2 ? goal[2] : 0, 1); });
        m.run(8, t -> steer(x0, y0, Math.toDegrees(hh), 1)); letGo(); m.run(0.5, null); say(f("   ended %.1f in away", Math.hypot(p.chassis.x - x0, p.chassis.y - y0))); tapA(); screen("DRIFT"); end();
    }
    static boolean spun; static double[] goal;
    static void letGo() { m.driveX(0); m.driveY(0); m.turnX(0); }
    /** A driver who can see the robot. */
    static void steer(double x, double y, double deg, double most) {
        double dx = x - p.chassis.x, dy = y - p.chassis.y, far = Math.hypot(dx, dy), d = Math.atan2(dy, dx) - p.chassis.h, push = Math.min(most, far / 14 + (far > 0.7 ? 0.12 : 0)), turn = Pose.wrap(Math.toRadians(deg) - p.chassis.h);
        m.driveY((-push * Math.cos(d))); m.driveX((-push * Math.sin(d))); m.turnX(-Math.max(-0.8, Math.min(0.8, 1.2 * turn + (Math.abs(turn) > 0.03 ? 0.1 * Math.signum(turn) : 0))));
    }
    static void drive() {
        carry(-20, -20, 45); begin(new DriveCheck(), "6 Drive Check"); double x = p.chassis.x, y = p.chassis.y; double[] far = {0}; m.run(16, t -> { m.pad1.a = !m.says("DONE"); far[0] = Math.max(far[0], Math.hypot(p.chassis.x - x, p.chassis.y - y)); }); m.pad1.a = false; screen("6 Drive Check, done"); check("room", far[0] < 60, f("went %.0f in", far[0])); check("saved", m.says("DONE. Saved"), ""); end();
    }
    static void turret() {
        carry(-20, -20, 45); begin(new TurretCheck(), "7 Turret Check"); if (kind == 0) { check("no turret", m.says("Skip this one"), String.join(" / ", m.screen)); end(); return; } double right = Double.isNaN(p.turretLimitRight) ? p.turretLimit : p.turretLimitRight, l = Math.toDegrees(p.turretLimit) - 3, rr = Math.toDegrees(right) - 3;
        boolean half = l < 91 && m != null; double[] go = {1.0, half ? 46 : 91, l, -rr, 4}; int n = 0; for (double q : go) { screen("next"); hand(q); if (half && n == 1) tap(b -> m.pad1.x = b); else tapA(); n++; }
        double[] top = {0, 0}; m.run(1, null); m.runUntil(60, () -> { top[0] = Math.max(top[0], Math.toDegrees(p.turretAngle())); top[1] = Math.min(top[1], Math.toDegrees(p.turretAngle())); return !m.says("Testing the motor"); });
        screen(f("7 Turret Check, done. It went from %.0f to %.0f", top[1], top[0])); double real = p.turretGear * p.turret.spec.ticksPerRev; check("turret", m.says("DONE. Saved") && Math.abs(Settings.Turret.TICKS_PER_TURN / real - 1) < 0.02, f("real %.0f ticks", real)); end();
    }
    static void tune() { tune(false); }
    static void tune(boolean stand) {
        carry(-12.75, -61.4, 90); p.weight = -1000; p.audienceUp = true; p.setAlliance(true); p.weight = -1000; begin(new TuneShots(), "8 Shot Tuner"); int two = 0; boolean moved = false;
        for (int ball = 0; ball < 30 && !m.says("Done! Press START"); ball++) {
            if (m.says("Now the farther place (Y)") && !moved) { screen("told to move"); if (Settings.Names.TURRET_MOTOR.isEmpty()) carry(-57.8, -57.8, 45); else carry(-61.4, -61.4, 90); tap(b -> m.pad1.y = b); screen("pressed Y"); moved = true; }
            p.onBoard = 1; int before = p.shots.size(); tapA(); double limit = m.time() + 9; while (!m.says("WHAT DID IT DO") && !m.says("A (cross) = shoot") && m.time() < limit) m.run(0.1, null);
            if (!m.says("WHAT DID IT DO")) { screen("didn't shoot"); break; }
            m.run(1, null); if (p.shots.size() == before) { screen("no ball!"); tap(b -> m.pad1.dpad_left = b); continue; }
            double[] s = p.shots.get(before); if (p.shots.size() > before + 1) two++;
            String saw = s[4] == 1 ? "IN" : s[3] > 90 ? (s[1] < 2200 ? "SHORT" : "SHORT") : s[3] > 1.5 && s[3] < 10 && Math.abs(s[2]) > 5 ? "side" : s[3] > 6 ? "LONG" : "SHORT"; say(f("   ball %d: %.0f rpm, %.1f right, %.1f up: %s   %s", ball + 1, s[1], s[2], s[3], saw, String.join(" / ", m.screen.subList(1, m.screen.size())).replace("\n", " ").replaceAll("Wheel.*", "")));
            if (saw.equals("IN")) tap(b -> m.pad1.dpad_right = b); else if (saw.equals("LONG")) tap(b -> m.pad1.dpad_up = b); else if (saw.equals("SHORT")) tap(b -> m.pad1.dpad_down = b); else tap(b -> m.pad1.dpad_left = b);
        }
        screen("all shot"); tap(b -> m.pad1.start = b); m.run(0.3, null); screen("8 Shot Tuner, START"); check("tuner saved", m.says("SAVED after"), f("really %.4f per RPM and %.0f degrees, two balls came out %d times", 0.085 * (1 + p.speedError), p.launchDegrees, two)); end();
    }
    static void auto(boolean red, int plan, boolean second) {
        double[] s = second ? Settings.Auto.START_SECOND : Settings.Auto.START_FIRST; double k = red ? 1 : -1; p.setAlliance(red); p.floor.clear(); carry(k * s[0], k * s[1], s[2] + (red ? 0 : 180)); p.onBoard = 4; p.hits = p.shot = p.tips = p.misses = 0; p.timesOverFour = 0; if (second) { p.audienceUp = !p.audienceUp; p.weight = 0; }
        Try.garden(p, red); say(f("\n================ Auto %s plan %d %s, battery %.1f", red ? "red" : "blue", plan, second ? "second" : "first", p.world.battery.restVolts)); MainAuto op = new MainAuto(); Try.choose(m, op, red, plan); if (second != m.says("We shoot: SECOND")) m.tap(g -> g.y = true, g -> g.y = false); screen("Auto, INIT"); m.start();
        boolean[] shown = {false}; m.run(30, t -> { if (t > 2 && !shown[0]) { shown[0] = true; screen("Auto at 2 s"); } if (Boolean.getBoolean("spy") && (int) (t * 10) != spyAt && t < 4) { spyAt = (int) (t * 10); Robot r = Bot.of(op); say(f("      %.1f wheel %.0f real %.0f of %.0f turret %.1f of %.1f chance %.2f %s", t, r.now.wheelRpm, p.wheelRpm(), r.now.wheelTargetRpm, Math.toDegrees(p.turretAngle()), Math.toDegrees(r.now.turretTarget), r.plan.chance, r.shooting.getNote())); } }); screen("Auto, end"); for (double[] q : p.shots) if (q[0] > m.startedAt) say(f("   shot at %.1f s, %.0f rpm, %.1f right, %.1f up %s", q[0] - m.startedAt, q[1], q[2], q[3], q[4] > 0 ? "IN" : "miss")); int want = plan == 0 ? 0 : plan == 3 && !second ? 6 : 3; double px = k * p.chassis.x, py = k * p.chassis.y;
        check("auto scores", p.hits >= want, f("shot %d, in %d, ended %.0f, %.0f, five %d, %d left (thinks %d)", p.shot, p.hits, px, py, p.timesOverFour, p.onBoard, Bot.of(op).balls.getOnBoard())); if (plan >= 2) check("parked", px < -47 && py > 23 && !p.chassis.touchedWall, f("%.0f %.0f wall %b", px, py, p.chassis.touchedWall)); m.stop(); rules(); p.world.advance(6); p.broken.clear();
    }
    /** TeleOp. Rounds of: pick up four, go somewhere on the good side, press a button. The hive never tips, so we can count how many go in. */
    static void tele(boolean red, String buttons, boolean corner) {
        double k = red ? 1 : -1; int turn = red ? 0 : 180; p.setAlliance(red); p.weight = -1000; p.floor.clear(); say("\n================ TeleOp " + (red ? "red" : "blue") + f(", battery %.1f", p.world.battery.restVolts)); if (corner) carry(-61.4 * k, -61.4 * k, 90 + turn);
        MainTeleOp op = new MainTeleOp(); m.init(op, 0.5, null); if (red) m.tap(g -> g.b = true, g -> g.b = false); else m.tap(g -> g.x = true, g -> g.x = false); screen("TeleOp, INIT"); m.start(); m.run(0.3, null);
        if (corner) { m.run(1.3, t -> m.pad1.start = true); m.pad1.start = false; m.run(0.3, null); } screen("TeleOp"); Robot r = Bot.of(op); if (r.now.hiveUp == HiveSide.REAR == p.audienceUp) { boolean right = p.audienceUp == red; tap(b -> { if (right) m.pad1.dpad_right = b; else m.pad1.dpad_left = b; }); }
        double side = p.audienceUp ? -1 : 1; Map<String, int[]> score = new TreeMap<>(); double off = 0;
        // Get to the good side first, around the hive
        for (int c = 0; c < buttons.length(); c++) {
            char b = buttons.charAt(c); double hx = -12.75 * k; 
            goTo(-46 * k, p.chassis.y * 0 + 0, 90 + turn, 0.8, Math.signum(p.chassis.y) != side); goTo(-40 * k, 50 * side, 90, 0.8, true);
            if (!r.balls.isFull()) { tap(q -> m.pad1.right_bumper = q); m.run(0.5, null); for (int n = 0; n < 9 && !r.balls.isFull(); n++) { feed(); m.run(0.5 + 0.3 * luck.nextDouble(), null); } p.floor.clear(); }
            int had = p.onBoard, thinks = r.balls.getOnBoard(); double tx, ty, td = 360 * luck.nextDouble(), dd; do { tx = hx + (luck.nextDouble() - 0.5) * 64; ty = side * (45 + 14 * luck.nextDouble()); dd = Math.hypot(tx - hx, Math.abs(ty) - 16.5); } while (dd < 38 || Math.abs(tx - hx) > 0.75 * (Math.abs(ty) - 16.5) || Math.abs(tx) > 58);
            if (b == 'w' || b == 'l' || b == 'r') { double sideX = b == 'w' ? hx : p.audienceUp == (b == 'r') ? -61.4 : 61.4; if (Math.abs(sideX - hx) > 60) sideX = -61.4 * k; tx = sideX; ty = side * 61.4; td = side < 0 ? 90 : -90; }
            goTo(tx, ty, td, 1, true); if (b == 'w' || b == 'l' || b == 'r') { double turned = kind == 0 && b != 'w' ? Math.toRadians(td == 90 == hx > tx ? -47 : 47) : 0, in = turned == 0 ? 1 : 57.6 / 61.4; p.place(tx * in, ty * in, td + Math.toDegrees(turned)); m.run(0.3, null); }      // no turret motor: turn the robot in the corner
            int shot = p.shot, hits = p.hits; double t0 = m.time(); String name = "" + b;
            if (b == 'w' || b == 'l' || b == 'r') { boolean left = (side < 0) == (tx < hx); if (b != 'w') left = !(td == 90 ? hx > tx : hx < tx); boolean l = left; char bb = b; tap(q -> m.pad1.y = q); m.run(0.3, null); tap(q -> { if (bb == 'w') m.pad1.a = q; else if (l) m.pad1.x = q; else m.pad1.b = q; }); name = b == 'w' ? "backup wall" : "backup corner, hive on " + (l ? "left" : "right"); }
            else if (b == 'b') { tap(q -> m.pad1.b = q); double gx = 2 * hx - tx, gy = side * 57, gd = td; m.run(4, t -> steer(gx, gy, gd, 0.45)); letGo(); }
            else tap(q -> { if (b == 'a') m.pad1.a = q; else m.pad1.x = q; });
            m.run(0.3, null); double limit = m.time() + 9; while (p.onBoard > 0 && m.time() < limit) m.run(0.05, null); double took = m.time() - t0; m.run(1.5, null);
            if (p.onBoard > 0) { screen("still has " + p.onBoard); } int got = p.hits - hits, went = p.shot - shot; int[] q = score.computeIfAbsent(name, z -> new int[3]); q[0] += got; q[1] += went; q[2]++;
            double err = Math.hypot(r.now.pose.x - p.chassis.x, r.now.pose.y - p.chassis.y); off = Math.max(off, err);
            say(f("   %s from (%.0f, %.0f): had %d (thinks %d), shot %d, in %d, %.1f s, position off %.1f in, counted %d left", name, tx, ty, had, thinks, went, got, took, err, r.balls.getOnBoard()));
            if (name.startsWith("backup")) tap(z -> m.pad1.y = z); else if (String.valueOf(Bot.get(op, "mode")).equals("MOVING")) tap(z -> m.pad1.b = z);
            tap(z -> { }); if (Boolean.TRUE.equals(Bot.get(op, "intakeOn"))) tap(z -> m.pad1.right_bumper = z);
        }
        for (Map.Entry<String, int[]> e : score.entrySet()) check(e.getKey(), e.getValue()[0] >= 0.75 * e.getValue()[1] && e.getValue()[1] >= 4 * e.getValue()[2], f("%d of %d in, %d loads", e.getValue()[0], e.getValue()[1], e.getValue()[2]));
        check("position", off < 3, f("worst %.1f in", off)); check("five", p.timesOverFour == 0, "" + p.timesOverFour); screen("TeleOp, end"); end();
    }
    static void goTo(double x, double y, double deg, double most, boolean yes) { if (!yes) return; double end = m.time() + 7; while (m.time() < end && (Math.hypot(x - p.chassis.x, y - p.chassis.y) > 2 || Math.abs(Pose.wrap(Math.toRadians(deg) - p.chassis.h)) > 0.15)) m.run(0.02, t -> steer(x, y, deg, most)); letGo(); m.run(0.2, null); }

    public static void main(String[] a) throws Exception {
        kind = Integer.parseInt(a[0]); seed = Long.getLong("seed", 1); File file = new File(a[1]); Measured.file = file; build(); Settings.Switches.LIVE_VIEW = false;
        say("\n@@@@@@@@ robot " + kind + " turned on, " + Arrays.toString(a)); if (!a[2].equals("motors") && !Boolean.getBoolean("untyped")) typedCode();
        for (int i = 2; i < a.length; i++) { String s = a[i]; p.world.battery.restVolts = restVolts; restVolts = Math.max(11.8, restVolts - 0.1);
            if (s.startsWith("auto")) { String[] q = s.split(","); auto(q[1].equals("red"), Integer.parseInt(q[2]), q.length > 3); } else if (s.startsWith("tele")) { String[] q = s.split(","); tele(q[1].equals("red"), q[2], q.length > 3); }
            else switch (s) { case "motors": motors(); break; case "tuner": tuner(); break; case "shots": shots(); break; case "intake": intake(); break; case "position": position(); break; case "drive": drive(); break; case "turret": turret(); break; case "tune": tune(); break; case "restart": restart(); break;
                case "list": for (String q : Measured.list()) say("saved: " + q); break; case "low": restVolts = p.world.battery.restVolts = 12.3; break; default: DayMore.go(s); } }
        if (!Measured.getProblem().isEmpty()) say("PROBLEM " + Measured.getProblem()); say(bad + " BAD"); System.exit(0);
    }
}
