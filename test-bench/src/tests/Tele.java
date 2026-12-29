package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.opmodes.*;
import org.firstinspires.ftc.teamcode.robot.*;
import org.firstinspires.ftc.teamcode.shared.*;
import org.firstinspires.ftc.teamcode.simple.*;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import java.io.File;
import java.util.*;

/** Checks that TeleOp does what the buttons say, one short scene at a time. Prints PASS or FAIL for each. */
public final class Tele {
    static PretendRobot p; static Match m; static MainTeleOp op; static Robot r; static int failed = 0, passed = 0;
    static void check(String what, boolean ok, String more) { if (ok) passed++; else failed++; System.out.println((ok ? "PASS  " : "FAIL  ") + what + (more.isEmpty() ? "" : "   (" + more + ")")); }
    static String f(String s, Object... a) { return String.format(Locale.US, s, a); }

    /** Robot sitting somewhere, ready to drive, holding some balls. */
    static void scene(long seed, boolean red, double x, double y, double deg, int balls) {
        if (!red) { x = -x; y = -y; deg += 180; }
        MatchMemory.forget(); p = new PretendRobot(seed); p.setAlliance(red); p.place(x, y, deg); p.onBoard = balls; p.weight = -1000; m = new Match(p); op = new MainTeleOp();
        MatchMemory.savedAtMillis = System.currentTimeMillis(); MatchMemory.alliance = red ? Alliance.RED : Alliance.BLUE; MatchMemory.pose = Pose.degrees(x, y, deg); MatchMemory.poseGood = true; MatchMemory.ballsOnBoard = balls; MatchMemory.hiveUp = p.audienceUp ? HiveSide.AUDIENCE : HiveSide.REAR; MatchMemory.hiveWeight = -1000;
        begin(op);
    }
    static void begin(MainTeleOp o) { op = o; m.init(op, 0.5, null); r = Bot.of(op); m.start(); m.run(0.2, null); }
    static void press(java.util.function.Consumer<Boolean> b) { m.run(0.1, t -> b.accept(true)); b.accept(false); m.run(0.05, null); }
    static String mode() { return String.valueOf(Bot.get(op, "mode")); }
    static void clean(String name) { check(name + ": no rules broken", p.broken.isEmpty(), p.broken.toString()); }
    static double from(double x, double y) { return Math.hypot(p.chassis.x - x, p.chassis.y - y); }

    interface Scene { void run() throws Exception; }
    static final Map<String, Scene> scenes = new LinkedHashMap<>();
    static {
        scenes.put("A button", () -> { for (boolean red : new boolean[]{true, false}) {
            scene(1, red, -45, -25, 40, 4); press(b -> m.pad1.a = b); String was = mode(); double t0 = m.time(); while (mode().equals("QUICK") && m.time() < t0 + 8) m.run(0.05, null);
            check("A " + (red ? "red" : "blue") + ": shoots all four and gives control back", was.equals("QUICK") && mode().equals("DRIVE") && p.shot == 4 && p.onBoard == 0, f("mode %s, %d shot, %d in, %.1f s", mode(), p.shot, p.hits, m.time() - t0));
            m.run(1, null); check("A " + (red ? "red" : "blue") + ": at least 3 of 4 go in", p.hits >= 3, p.hits + " in"); clean("A"); }
        });
        scenes.put("A then sticks", () -> { scene(2, true, -45, -25, 40, 4); press(b -> m.pad1.a = b); m.run(0.2, null); m.run(0.3, t -> m.pad1.left_stick_y = -0.8f); check("Sticks take control back from A", mode().equals("DRIVE"), mode()); m.pad1.left_stick_y = 0; int s = p.shot; m.run(1, null); check("...and it stops shooting", p.shot <= s + 1, p.shot - s + " more"); });
        scenes.put("A while pushing sticks", () -> { scene(2, true, -45, -25, 40, 4); m.pad1.left_stick_y = -0.6f; m.run(0.3, null); press(b -> m.pad1.a = b); check("A works even if the stick was already pushed", mode().equals("QUICK"), mode()); m.pad1.left_stick_y = 0; m.run(5, null); check("...and it finishes", p.shot == 4, p.shot + " shot"); });
        scenes.put("A again cancels", () -> { scene(3, true, -45, -25, 40, 4); press(b -> m.pad1.a = b); press(b -> m.pad1.a = b); check("Pressing A again cancels", mode().equals("DRIVE"), mode()); });
        scenes.put("A empty", () -> { scene(3, true, -20, -50, 90, 0); press(b -> m.pad1.a = b); m.run(4, null); check("A with no balls ends by itself", mode().equals("DRIVE"), mode()); });
        scenes.put("A wrong side", () -> { scene(4, true, -20, 45, -90, 4); p.audienceUp = false; press(b -> m.pad1.a = b); m.run(4, null); check("A on the side we thought was down: believes the driver and shoots there", p.hits >= 3 && r.now.hiveUp == HiveSide.REAR, p.hits + " in, up " + r.now.hiveUp); });
        scenes.put("A beside the hive", () -> { scene(4, true, -45, 5, 0, 4); double x = p.chassis.x, y = p.chassis.y; press(b -> m.pad1.a = b); m.run(3, null); check("A beside the hive doesn't drive through it or waste balls", from(x, y) < 6 && p.shot == 0, f("moved %.0f in, %d shot, says ", from(x, y), p.shot) + r.shooting.getNote()); });
        scenes.put("X while turning", () -> { scene(4, true, -30, -56, -100, 4); Settings.Switches.TURRET_AIM = false; press(b -> m.pad1.x = b); m.run(6, null); Settings.Switches.TURRET_AIM = true; check("X waits until the robot has turned around, then shoots", p.shot == 4 && p.hits >= 3, p.shot + " shot, " + p.hits + " in"); });
        scenes.put("X holds", () -> { scene(5, true, -25, -55, 70, 0); r.balls.setOnBoard(4); p.onBoard = 4; double x = p.chassis.x, y = p.chassis.y; press(b -> m.pad1.x = b); m.run(0.3, null); double[] far = {0};
            m.run(1.0, t -> { p.chassis.shoveX = 60; far[0] = Math.max(far[0], from(x, y)); }); p.chassis.shoveX = 0; m.run(1.5, t -> far[0] = Math.max(far[0], from(x, y)));
            check("X holds against a shove", far[0] < 5 && from(x, y) < 2.5, f("pushed %.1f in, ended %.1f in away", far[0], from(x, y))); check("X shoots all four", p.shot == 4, p.shot + " shot, " + p.hits + " in"); });
        scenes.put("X far away", () -> { scene(6, true, -55, 40, 0, 4); press(b -> m.pad1.x = b); m.run(6, null); check("X shoots even from a bad place", p.shot == 4, p.shot + " shot, " + p.hits + " in"); });
        scenes.put("B drives", () -> { scene(7, true, -35, -50, 60, 4); press(b -> m.pad1.b = b); double x = p.chassis.x; m.run(1.5, t -> m.pad1.left_stick_x = 0.4f); m.pad1.left_stick_x = 0; check("B lets you drive", mode().equals("MOVING") && from(x, -50) > 8, mode() + f(" moved %.0f", from(x, -50))); m.run(4, null); check("B shoots", p.shot >= 4, p.shot + " shot, " + p.hits + " in"); });
        scenes.put("B wrong side", () -> { scene(8, true, -20, 45, -90, 4); press(b -> m.pad1.b = b); m.run(4, null); check("B doesn't shoot from the wrong side", p.shot == 0, p.shot + " shot, says: " + r.shooting.getNote()); });
        scenes.put("Backup shots", () -> {
            double[][] spots = {{-12.75, -61.4, 90, 0}, {-61.4, -61.4, 90, 2}, {-61.4, 61.4, -90, 1}};
            for (double[] q : spots) for (boolean red : new boolean[]{true, false}) {
                scene(9, red, q[0], q[1], q[2], 4); boolean rear = q[1] > 0; p.audienceUp = red != rear; p.pinpoint.fault = com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus.FAULT_NO_PODS_DETECTED; m.run(0.5, null);
                press(b -> m.pad1.y = b); check("Y turns on the backup shots", m.says("BACKUP") || (Boolean) Bot.get(op, "backupShotsOn"), "");
                if (q[3] == 0) press(b -> m.pad1.a = b); else if (q[3] == 1) press(b -> m.pad1.x = b); else press(b -> m.pad1.b = b);
                m.run(5, null); check((red ? "Red" : "Blue") + " backup shot " + "AXB".charAt((int) q[3]) + " with the pods unplugged", p.shot == 4 && p.hits >= 3, p.shot + " shot, " + p.hits + " in"); }
        });
        scenes.put("Stop at four", () -> { scene(10, true, -40, -40, 90, 0); press(b -> m.pad1.right_bumper = b); Random rnd = PretendRobot.random(3); m.run(0.8, null);
            for (int k = 0; k < 9; k++) { p.floor.add(new double[]{p.chassis.x, p.chassis.y + 10}); m.run(0.25 + 0.3 * rnd.nextDouble(), null); p.floor.clear(); }
            m.run(0.6, null); check("Intake stops at four", p.onBoard == 4 && r.balls.getOnBoard() == 4, "has " + p.onBoard + ", counts " + r.balls.getOnBoard() + ", most ever " + p.mostOnBoard);
            m.run(0.5, t -> m.pad1.right_bumper = true); p.floor.add(new double[]{p.chassis.x, p.chassis.y + 10}); m.run(0.4, null); check("Holding the bumper runs it anyway", r.intake.getPower() > 0.5, f("power %.1f", r.intake.getPower())); m.pad1.right_bumper = false; });
        scenes.put("Fix the count", () -> { scene(11, true, -40, -40, 90, 2); press(b -> m.pad1.dpad_up = b); int up = r.balls.getOnBoard(); press(b -> m.pad1.dpad_down = b); press(b -> m.pad1.dpad_down = b); check("D-pad fixes the count", up == 3 && r.balls.getOnBoard() == 1, up + " then " + r.balls.getOnBoard()); });
        scenes.put("Wrong count", () -> { scene(12, true, -20, -50, 90, 4); r.balls.setOnBoard(0); press(b -> m.pad1.a = b); m.run(6, null); check("A empties the robot even if the count says 0", p.onBoard == 0, p.onBoard + " left"); });
        scenes.put("Trigger feeds", () -> { scene(13, true, -20, -50, 90, 4); m.run(3, t -> m.pad1.right_trigger = 1); m.pad1.right_trigger = 0; check("Right trigger feeds no matter what", p.shot >= 3, p.shot + " shot"); });
        scenes.put("Hub silent", () -> { scene(14, true, -25, -55, 70, 4); press(b -> m.pad1.x = b); m.run(0.2, null); double most = 0; p.hub.silentUntil = p.world.t + 0.06; double t0 = p.turretAngle(); m.run(0.06, null); double[] d = {0}; m.run(0.3, t -> d[0] = Math.max(d[0], Math.abs(p.turretAngle() - t0))); check("A silent hub for 0.06 s doesn't make the turret swing", d[0] < 0.25, f("%.0f degrees", Math.toDegrees(d[0]))); m.run(4, null); check("...and it still shoots", p.shot == 4, p.shot + " shot"); });
        scenes.put("Shooter encoder dies", () -> { scene(15, true, -20, -50, 90, 4); p.shooter.encoderPlugged = false; press(b -> m.pad1.x = b); m.run(8, null); check("Shoots with a dead shooter encoder", p.shot == 4, p.shot + " shot, " + p.hits + " in. Wheel " + Math.round(p.wheelRpm())); check("...and says so", m.says("encoder"), ""); });
        scenes.put("Missing motors", () -> { for (String name : new String[]{"sl", "sr", "turret", "intake", "transfer", "lfm"}) { MatchMemory.forget(); p = new PretendRobot(16); p.unconfigure(name); p.place(-20, -50, 90); m = new Match(p); boolean ok = true; String why = ""; try { begin(new MainTeleOp()); press(b -> m.pad1.a = b); m.run(1, null); why = m.says("No motor called \"" + name) ? "warned" : "NO WARNING"; ok = !why.startsWith("NO"); m.stop(); } catch (Throwable t) { ok = false; why = t.toString(); } check("Runs without \"" + name + "\"", ok, why); } });
        scenes.put("No Pinpoint", () -> { MatchMemory.forget(); p = new PretendRobot(17); p.unconfigure("pinpoint"); p.place(-20, -50, 90); p.onBoard = 4; m = new Match(p); begin(new MainTeleOp()); m.run(0.5, t -> m.pad1.left_stick_y = -0.5f); m.pad1.left_stick_y = 0; check("Drives without a Pinpoint", p.chassis.y > -47, f("y %.0f", p.chassis.y)); press(b -> m.pad1.x = b); double x = p.chassis.x, y = p.chassis.y; m.run(5, null); check("X doesn't drive off without a position", from(x, y) < 12, f("%.0f in", from(x, y))); });
        scenes.put("Pinpoint dies", () -> { scene(18, true, -45, -25, 40, 4); press(b -> m.pad1.a = b); m.run(0.3, null); p.pinpoint.fault = com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus.FAULT_X_POD_NOT_DETECTED; m.run(0.4, null); double x = p.chassis.x, y = p.chassis.y; m.run(1, null); check("Stops driving itself when the Pinpoint dies", from(x, y) < 6, f("%.0f in", from(x, y))); });
        scenes.put("Restart", () -> { scene(19, true, -45, -45, 90, 3); r.turret.setTarget(1.2, 0); m.run(1, t -> { }); press(b -> m.pad1.b = b); m.run(1.0, null); press(b -> m.pad1.b = b); double before = p.turretAngle(); Pose was = r.now.pose; int balls = r.balls.getOnBoard(); m.stop(); p.world.advance(3); begin(new MainTeleOp());
            check("Restart remembers the turret, position and balls", Math.abs(r.turret.getAngle() - p.turretAngle()) < 0.06 && r.now.pose.distanceTo(was) < 6 && r.balls.getOnBoard() == balls, f("turret %.2f really %.2f, moved %.1f, balls %d", r.turret.getAngle(), p.turretAngle(), r.now.pose.distanceTo(was), r.balls.getOnBoard())); });
        scenes.put("Stop", () -> { scene(20, true, -30, -45, 90, 4); press(b -> m.pad1.b = b); m.run(0.6, t -> { m.pad1.left_stick_y = -1; m.pad1.right_bumper = true; }); m.stop(); double most = 0; for (FakeMotor q : p.hub.motors) most = Math.max(most, Math.abs(q.getPower())); check("Stop turns every motor off", most == 0, f("%.2f", most)); });
        scenes.put("Park", () -> { for (boolean red : new boolean[]{true, false}) { scene(21, red, -45, 10, 0, 0); press(b -> m.pad1.left_stick_button = b); m.run(4, null); double x = p.chassis.x * (red ? 1 : -1), y = p.chassis.y * (red ? 1 : -1); check("Park " + (red ? "red" : "blue"), Math.hypot(x + 58, y - 35) < 3 && !p.chassis.touchedWall, f("at %.0f, %.0f", x, y)); } });
        scenes.put("Reset position", () -> { scene(22, true, -61.4, -61.4, 90, 0); r.position.moveTo(Pose.degrees(10, 10, 0)); m.run(0.2, null); m.run(1.3, t -> m.pad1.start = true); m.pad1.start = false; m.run(0.2, null); check("Holding START fixes the position", r.now.pose.distanceTo(Pose.degrees(-61.5, -61.5, 90)) < 0.5 && Math.abs(Pose.wrap(r.now.pose.heading - Math.PI / 2)) < 0.03, r.now.pose.toString()); });
        scenes.put("Hive side", () -> { scene(23, true, -20, 45, -90, 4); p.audienceUp = false; press(b -> m.pad1.dpad_left = b); check("D-pad left means the rear is up for red", r.now.hiveUp == HiveSide.REAR, "" + r.now.hiveUp); press(b -> m.pad1.a = b); m.run(5, null); check("...and A shoots there", p.hits >= 3, p.hits + " in"); });
        scenes.put("Tip", () -> { scene(24, true, -20, -58, 90, 4); p.weight = 6; r.hive.carryOn(Alliance.RED, HiveSide.AUDIENCE, 6); press(b -> m.pad1.x = b); m.runUntil(4, () -> p.tips == 1); m.run(0.6, null); press(b -> m.pad1.dpad_left = b); m.run(3, null); check("It pauses at a tip, and D-pad left stops it from wasting the rest", p.tips == 1 && r.now.hiveUp == HiveSide.REAR && p.shot <= 2, p.tips + " tips, up " + r.now.hiveUp + ", " + p.shot + " shot"); });
        scenes.put("Switches", () -> { boolean[] was = {Settings.Switches.SMART_AIM, Settings.Switches.SHOOTER_SPEED_CONTROL, Settings.Switches.TURRET_AIM, Settings.Switches.AUTO_DRIVE, Settings.Switches.STOP_AT_FOUR, Settings.Switches.KEEP_WARM};
            for (int k = 0; k < 6; k++) { Settings.Switches.SMART_AIM = k != 0; Settings.Switches.SHOOTER_SPEED_CONTROL = k != 1; Settings.Switches.TURRET_AIM = k != 2; Settings.Switches.AUTO_DRIVE = k != 3; Settings.Switches.STOP_AT_FOUR = k != 4; Settings.Switches.KEEP_WARM = k != 5;
                // plain power is only as good as the numbers from "2 Shooter Tuner", so use what it finds
                double[] guess = {Settings.Shooter.KS, Settings.Shooter.KV, Settings.Shooter.KA}; if (k == 1) { Settings.Shooter.KS = 0.618; Settings.Shooter.KV = 0.001956; Settings.Shooter.KA = 0.00204; }
                scene(25, true, -12.75, -60, 90, 4); press(b -> m.pad1.x = b); m.run(7, null); Settings.Shooter.KS = guess[0]; Settings.Shooter.KV = guess[1]; Settings.Shooter.KA = guess[2];
                check("With " + new String[]{"SMART_AIM", "SHOOTER_SPEED_CONTROL", "TURRET_AIM", "AUTO_DRIVE", "STOP_AT_FOUR", "KEEP_WARM"}[k] + " off, X still shoots", p.shot == 4 && p.hits >= 2, p.shot + " shot, " + p.hits + " in"); }
            Settings.Switches.SMART_AIM = was[0]; Settings.Switches.SHOOTER_SPEED_CONTROL = was[1]; Settings.Switches.TURRET_AIM = was[2]; Settings.Switches.AUTO_DRIVE = was[3]; Settings.Switches.STOP_AT_FOUR = was[4]; Settings.Switches.KEEP_WARM = was[5]; });
        scenes.put("Turret not checked", () -> { scene(26, true, -30, -50, 90, 4); Settings.Turret.CHECKED = false; m.stop(); p.world.advance(1); p.turretSpin.a = p.turretSpin.w = 0; begin(new MainTeleOp()); double[] pow = {0}; press(b -> m.pad1.a = b); m.run(6, t -> pow[0] = Math.max(pow[0], Math.abs(p.turret.getPower()))); check("An unchecked turret never moves, and the robot turns instead", pow[0] == 0 && p.shot == 4 && p.hits >= 3, f("turret power %.2f, %d shot, %d in", pow[0], p.shot, p.hits)); });
        scenes.put("Trim", () -> { scene(27, true, -12.75, -50, 90, 4); m.run(0.5, null); double before = r.plan.wheelRpm; press(b -> m.pad2.y = b); press(b -> m.pad2.y = b); m.run(0.2, null); check("Gamepad 2 Y shoots harder", Math.abs(r.plan.wheelRpm / before - 1.02) < 0.006, f("%.3f", r.plan.wheelRpm / before)); Settings.Shooter.SPEED_TRIM = 0; Settings.Turret.TRIM_DEGREES = 0; });
        scenes.put("Saved files", () -> { java.io.File folder = new java.io.File(System.getProperty("java.io.tmpdir"), "FIRST/livedata"); if (folder.exists()) for (java.io.File q : folder.listFiles()) q.delete();
            scene(29, true, -20, -58, 90, 4); m.stop(); Settings.Switches.SAVE_LOG_FILES = true; begin(new MainTeleOp()); press(b -> m.pad1.a = b); m.run(4, null); m.stop(); try { Thread.sleep(1500); } catch (InterruptedException e) { }
            Settings.Switches.SAVE_LOG_FILES = false; long lines = 0; StringBuilder names = new StringBuilder(); if (folder.exists()) for (java.io.File q : folder.listFiles()) names.append(q.getName()).append(" ").append(q.length()).append(" bytes, ");
            check("A run gets saved to a file", names.length() > 0, names.toString()); });
        scenes.put("Long match", () -> { scene(28, true, -30, -50, 90, 0); Random rnd = PretendRobot.random(8); double[] next = {1, 0, 0}; double[] goal = {20, -50}; press(b -> m.pad1.b = b); press(b -> m.pad1.right_bumper = b);
            m.run(115, t -> { if (Math.hypot(goal[0] - p.chassis.x, goal[1] - p.chassis.y) < 8) { goal[0] = -(Math.signum(goal[0])) * (15 + 25 * rnd.nextDouble()); goal[1] = -60 + 18 * rnd.nextDouble(); }
                double d = Math.atan2(goal[1] - p.chassis.y, goal[0] - p.chassis.x) - p.chassis.h; m.pad1.left_stick_y = (float) (-0.35 * Math.cos(d)); m.pad1.left_stick_x = (float) (-0.4 * Math.sin(d));
                if (t > next[0]) { p.floor.clear(); p.floor.add(new double[]{p.chassis.x + 10 * Math.cos(p.chassis.h), p.chassis.y + 10 * Math.sin(p.chassis.h)}); next[0] = t + 0.4 + 1.2 * rnd.nextDouble(); } });
            check("115 seconds of B with balls coming in", p.hits > 50 && p.timesOverFour <= 1, f("picked up %d (counted %d), shot %d (counted %d), %d in, five on board %d times, loop %.1f ms average, %.0f worst", p.pickedUp, r.balls.getTakenIn(), p.shot, r.balls.getShots(), p.hits, p.timesOverFour, m.averageLoop(), m.worstLoop())); clean("Long match"); });
        for (int plan = 0; plan < 4; plan++) { final int which = plan; scenes.put("Auto " + plan + " then TeleOp", () -> { for (boolean red : new boolean[]{true, false}) {
            MatchMemory.forget(); p = new PretendRobot(30 + which); p.setAlliance(red); double[] s = Settings.Auto.START_FIRST; p.place(red ? s[0] : -s[0], red ? s[1] : -s[1], red ? s[2] : s[2] + 180); p.onBoard = 4; if (which == 3) Try.garden(p, red); m = new Match(p); MainAuto auto = new MainAuto(); Try.choose(m, auto, red, which); m.start(); m.run(30, null); m.stop(); int shot = p.shot;
            p.world.advance(8); begin(new MainTeleOp()); double off = Math.hypot(r.now.pose.x - p.chassis.x, r.now.pose.y - p.chassis.y), deg = Math.toDegrees(Math.abs(Pose.wrap(r.now.pose.heading - p.chassis.h)));
            check("Auto " + which + (red ? " red" : " blue") + ": TeleOp starts knowing everything", off < 1.5 && deg < 1.5 && r.balls.getOnBoard() == p.onBoard && Math.abs(r.turret.getAngle() - p.turretAngle()) < 0.05 && r.now.alliance == (red ? Alliance.RED : Alliance.BLUE) && (r.now.hiveUp == HiveSide.AUDIENCE) == p.audienceUp, f("off by %.1f in and %.1f deg, balls %d of %d, shot %d, hive %s", off, deg, r.balls.getOnBoard(), p.onBoard, shot, r.now.hiveUp)); clean("Auto " + which); } }); }
        scenes.put("Simple programs", () -> {
            MatchMemory.forget(); p = new PretendRobot(40); p.place(-12.75, -58, 90); p.onBoard = 4; m = new Match(p); SimpleTeleOp s = new SimpleTeleOp(); m.init(s, 0.5, null); m.start(); m.run(0.5, t -> m.pad1.left_stick_y = -0.4f); m.pad1.left_stick_y = 0; check("Simple TeleOp drives", p.chassis.y > -56, f("y %.0f", p.chassis.y)); m.stop(); clean("Simple TeleOp");
            MatchMemory.forget(); p = new PretendRobot(41); p.place(-12.75, -61, 90); p.onBoard = 4; m = new Match(p); SimpleAuto q = new SimpleAuto(); m.init(q, 0.5, null); m.start(); m.run(12, null); m.stop(); check("Simple Auto leaves", p.chassis.y > -57, f("y %.0f, %d shot, %d in", p.chassis.y, p.shot, p.hits)); clean("Simple Auto"); });
    }
    public static void main(String[] a) throws Exception {
        Measured.file = File.createTempFile("measured", ".txt"); Measured.file.delete();
        Settings.Shooter.KV = 0.00195; Settings.Shooter.KA = 0.00215; Settings.Counting.RPM_PER_BALL = 55;        // as if "2 Shooter Tuner" and "3 Count Shots" had been run
        int part = a.length > 0 ? Integer.parseInt(a[0]) : 0, parts = a.length > 1 ? Integer.parseInt(a[1]) : 1, k = 0; String only = a.length > 2 ? a[2] : null;
        for (Map.Entry<String, Scene> s : scenes.entrySet()) { if (only != null ? !s.getKey().contains(only) : k++ % parts != part) continue; try { s.getValue().run(); } catch (Throwable t) { check(s.getKey(), false, t.toString() + " at " + (t.getStackTrace().length > 0 ? t.getStackTrace()[0] : "")); } }
        System.out.println(passed + " passed, " + failed + " failed");
    }
}
