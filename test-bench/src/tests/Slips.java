package tests;
import bench.*;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.aim.AimSettings;
import org.firstinspires.ftc.teamcode.checks.*;
import org.firstinspires.ftc.teamcode.robot.*;
import org.firstinspires.ftc.teamcode.shared.Pose;
import java.util.*;
import static tests.Tele.*;

/** What people and wires do wrong in the check programs: the robot goes the wrong way, a wire falls out, LONG and SHORT get mixed up. Nothing wrong may get saved. */
public final class Slips {
    static String screen() { return String.join(" / ", m.screen); }
    static boolean says(String s) { return m.says(s); }
    static void down() { press(b -> m.pad1.dpad_down = b); }
    static void fresh(int seed, boolean checked) {
        Measured.file = TempFolder.measured(); Measured.forgetAll(); Broken.reset(); PretendRobot.layout = 1; p = newRobot(seed); m = new Match(p); p.onBoard = 0; Settings.Position.CHECKED = checked;
    }
    /** Pushes one stick for a while. The heading gets held, like a careful driver does. */
    static void go(boolean left, double sign, double seconds) {
        double t0 = m.time(), h = p.chassis.h; m.run(seconds + 0.5, t -> { double q = t - t0 < seconds ? -0.9 * sign : 0; m.turnX(t - t0 < seconds ? 2 * (p.chassis.h - h) : 0); if (left) m.driveX(q); else m.driveY(q); }); m.turnX(0); m.driveX(0); m.driveY(0);
    }
    static void position() { p.place(0, 0, 0); m.init(new PositionCheck(), 0.6, null); m.start(); m.run(0.3, null); }
    static void part(boolean left, double sign, double seconds) { Broken.pressA(); go(left, sign, seconds); Broken.pressA(); m.run(0.1, null); }

    static void positionCheck() {
        for (int k = 0; k < 4; k++) {           // which pods count backward compared to Settings
            boolean f = k % 2 == 1, s = k > 1; fresh(1 + k, false); if (f) p.pinpoint.forwardBackward ^= true; if (s) p.pinpoint.sidewaysBackward ^= true; position(); String pods = "Position Check, pods " + k + ": ";
            boolean was = Settings.Position.FORWARD_POD_REVERSED; part(false, -1, 1.1); check(pods + "driven backward, it says so and saves nothing", says("You drove it BACKWARD") && !Settings.Position.CHECKED && Settings.Position.FORWARD_POD_REVERSED == was, screen());
            for (int i = 0; i < 2 && !says("GOOD. It saw"); i++) part(false, 1, 1.1); check(pods + "forward is good after that", says("GOOD. It saw"), screen());
            down(); was = Settings.Position.SIDEWAYS_POD_REVERSED; part(true, -1, 1.45); check(pods + "driven to its right, it says so and saves nothing", says("You drove it to its RIGHT") && !Settings.Position.CHECKED && Settings.Position.SIDEWAYS_POD_REVERSED == was, screen());
            for (int i = 0; i < 2 && !says("GOOD. It saw"); i++) part(true, 1, 1.45); check(pods + "left is good after that", says("GOOD. It saw") && Settings.Position.CHECKED, screen());
            m.run(0.3, null); Pose now = Bot.of(m.op).now.pose, before = new Pose(now.x, now.y, now.heading); double x = p.chassis.x, y = p.chassis.y; go(false, 1, 0.6); go(true, 1, 0.6); now = Bot.of(m.op).now.pose;
            check(pods + "and then it knows where it is", Math.hypot(now.x - before.x - (p.chassis.x - x), now.y - before.y - (p.chassis.y - y)) < 1.5, tests.Tele.f("off by %.1f", Math.hypot(now.x - before.x - (p.chassis.x - x), now.y - before.y - (p.chassis.y - y)))); m.stop();
        }
        fresh(5, false); p.pinpoint.forwardSlip = 0.6; position(); part(false, 1, 1.1); check("Position Check, a pod slips: not good", says("NOT GOOD. It saw") && says("it should be about 24") && !Settings.Position.CHECKED, screen()); m.stop();
        for (int way = -1; way < 2; way += 2) for (int left = 0; left < 2; left++) {           // somebody pushes it by hand, and maybe the wrong way
            fresh(7, false); position(); if (left == 1) down(); boolean was = Settings.Position.FORWARD_POD_REVERSED, was2 = Settings.Position.SIDEWAYS_POD_REVERSED; boolean good = false;
            for (int i = 0; i < 2; i++) { Broken.pressA(); int w = way, l = left; m.run(2, t -> { if (l == 0) p.chassis.x += w * 0.0835; else p.chassis.y += w * 0.0835; }); Broken.pressA(); m.run(0.1, null); good |= says("GOOD. It saw") && !says("NOT GOOD"); }
            check("Position Check, pushed by hand " + (way > 0 ? "the right way" : "the wrong way") + (left == 1 ? ", part 2" : "") + ": it asks for the stick, and flips nothing", says("Don't push it by hand") && !good && Settings.Position.FORWARD_POD_REVERSED == was && Settings.Position.SIDEWAYS_POD_REVERSED == was2 && !Settings.Position.CHECKED, screen()); m.stop();
        }
        for (int left = 0; left < 2; left++) for (int deg = 60; deg < 200; deg += 60) {         // A first, and then they turn it to where there's room
            fresh(8, true); position(); if (left == 1) down(); boolean was = Settings.Position.FORWARD_POD_REVERSED, was2 = Settings.Position.SIDEWAYS_POD_REVERSED; boolean good = false; double goal = Math.toRadians(deg);
            for (int i = 0; i < 2; i++) { p.place(0, 0, 0); m.run(0.5, null); Broken.pressA(); m.run(4, t -> m.turnX(-Math.max(-0.8, Math.min(0.8, 2 * (goal - p.chassis.h))))); go(left == 1, 1, left == 1 ? 1.45 : 1.1); Broken.pressA(); m.run(0.1, null); good |= says("GOOD. It saw"); }
            check("Position Check, turned " + deg + " degrees after A" + (left == 1 ? ", part 2" : "") + ": it says so, and flips nothing", says("The robot turned on the way") && !good && Settings.Position.FORWARD_POD_REVERSED == was && Settings.Position.SIDEWAYS_POD_REVERSED == was2 && !Settings.Position.CHECKED, screen()); m.stop();
        }
        for (int left = 0; left < 2; left++) for (double ease : new double[]{0.1, 0.2}) {       // wheels that are hard to push. They go too far, and then very gently back to the tape
            fresh(9, false); hard(); position(); if (left == 1) down(); Broken.pressA(); boolean l = left == 1; double far = goTo(l, 1, 28); double t0 = m.time(); while (m.time() - t0 < 8 && at(l) > 24.3) m.run(0.02, t -> stick(l, t - t0 < 3 ? -0.2 : -Math.min(1, 0.3 + ease * (t - t0 - 3)))); stick(l, 0); m.run(0.4, null); Broken.pressA(); m.run(0.1, null);
            check("Position Check, too far and then gently back" + (l ? ", part 2" : "") + " " + ease + ": good", says("GOOD. It saw"), tests.Tele.f("went to %.1f, then back to %.1f: ", far, at(l)) + screen()); m.stop();
        }
        for (int left = 0; left < 2; left++) for (double after : new double[]{0.1, 0.5}) {      // a pod's wire falls out on the way, and that pod stops counting
            boolean l = left == 1; fresh(10, false); position(); if (l) down(); Broken.pressA(); double t0 = m.time(); m.run(1.2, t -> { stick(l, 0.9); if (t - t0 > after) { p.pinpoint.fault = l ? DeviceStatus.FAULT_Y_POD_NOT_DETECTED : DeviceStatus.FAULT_X_POD_NOT_DETECTED; if (l) p.pinpoint.sidewaysStuck = true; else p.pinpoint.forwardStuck = true; } }); stick(l, 0); m.run(0.4, null); Broken.pressA(); m.run(0.1, null);
            boolean told = says("X is the forward pod's wire"); p.pinpoint.fault = null; p.pinpoint.forwardStuck = p.pinpoint.sidewaysStuck = false; p.place(0, 0, 0); m.run(1, null); part(l, 1, l ? 1.45 : 1.1); check("Position Check, a wire falls out after " + after + " s" + (l ? ", part 2" : "") + ", and they push it back in: the next try is good", told && says("GOOD. It saw"), screen()); m.stop();
        }
        for (int left = 0; left < 2; left++) {          // the Pinpoint's own plug is out for a moment before they start. Without power it forgets our numbers
            boolean l = left == 1; fresh(11, false); position(); if (l) down(); boolean was = Settings.Position.FORWARD_POD_REVERSED, was2 = Settings.Position.SIDEWAYS_POD_REVERSED; p.pinpoint.badUntil = p.world.t + 1; p.pinpoint.blink(1.3); m.run(3, null); p.place(0, 0, 0); m.run(1, null); part(l, 1, l ? 1.45 : 1.1);
            check("Position Check, the Pinpoint's plug was out" + (l ? ", part 2" : "") + ": good, and flips nothing", says("GOOD. It saw") && Settings.Position.FORWARD_POD_REVERSED == was && Settings.Position.SIDEWAYS_POD_REVERSED == was2, screen()); m.stop();
        }
        fresh(12, false); position(); part(false, 1, 1.1); down(); part(true, 1, 1.45); Broken.pressA(); m.run(1.5, null); boolean hidden = !says("GOOD. It saw"); Broken.pressA(); m.run(0.1, null);
        check("Position Check, A pressed twice at the end, and once more: GOOD is back, and it stays checked", hidden && says("GOOD. It saw") && Settings.Position.CHECKED, screen()); m.stop();
        fresh(13, true); position(); Broken.pressA(); m.run(0.1, null); Broken.pressA(); m.run(0.1, null); check("Position Check, A twice at the start: it stays checked, and it still works", Settings.Position.CHECKED, screen()); go(false, 1, 1.1); Broken.pressA(); m.run(0.1, null); check("Position Check, A twice at the start, and then driven: good", says("GOOD. It saw"), screen()); m.stop();
        for (DeviceStatus fault : new DeviceStatus[]{DeviceStatus.FAULT_X_POD_NOT_DETECTED, DeviceStatus.FAULT_Y_POD_NOT_DETECTED, DeviceStatus.FAULT_NO_PODS_DETECTED}) {
            fresh(6, true); position(); Broken.pressA(); go(false, 1, 0.6); p.pinpoint.fault = fault; go(false, 1, 0.5); Broken.pressA(); m.run(0.1, null);
            check("Position Check, " + fault + " in the middle: it says so, and the position is off", says("The Pinpoint says " + fault) && says("X is the forward pod's wire") && !Settings.Position.CHECKED, screen());
            p.pinpoint.fault = null; m.run(0.5, null); for (int i = 0; i < 2 && !says("GOOD. It saw"); i++) part(false, 1, 1.1); check("Position Check, " + fault + " and it's fixed again: good", says("GOOD. It saw"), screen()); m.stop();
        }
    }

    // These wheels are as hard to push as the real ones: they need almost a third of the power to start.
    static void hard() { p.chassis.rubNm = 0.35; }
    static void stick(boolean left, double v) { if (left) m.driveX(-v); else m.driveY(-v); m.turnX(v == 0 ? 0 : 2 * p.chassis.h); }
    static double at(boolean left) { return left ? p.chassis.y : p.chassis.x; }
    static double goTo(boolean left, double v, double inches) { double t0 = m.time(); while (m.time() - t0 < 10 && at(left) < inches) m.run(0.02, t -> stick(left, v)); stick(left, 0); m.run(0.4, null); return at(left); }

    static void drive(double seconds) { p.place(-30, -30, 30); m.init(new DriveCheck(), 0.6, null); m.start(); m.run(0.2, null); m.run(seconds, t -> m.pad1.a = true); m.pad1.a = false; m.run(0.2, null); }

    static void driveCheck() {
        fresh(10, false); drive(20); check("Drive Check before Position Check: it works", says("DONE. Saved.") && !Settings.Position.CHECKED, screen()); m.stop();
        for (int k = 1; k < 3; k++) { fresh(10 + k, k == 1); if (k == 1) p.pinpoint.forwardBackward ^= true; else p.pinpoint.sidewaysBackward ^= true; drive(20); check("Drive Check, a pod counts backward (" + k + "): it notices, and saves nothing", says("The position went the wrong way") && !says("DONE"), screen()); m.stop(); }
        for (int k = 0; k < 2; k++) {
            fresh(13 + k, true); FakeMotor a = k == 0 ? p.lf : p.lb, b = k == 0 ? p.rb : p.rf; FakeMotor.Load load = a.load; a.load = b.load; b.load = load; int way = a.mounted; a.mounted = b.mounted; b.mounted = way; drive(8);
            check("Drive Check, two motor plugs swapped (" + k + "): it stops right away and says so", says("two wheel motors are plugged into each other's sockets") && p.chassis.speed() < 1 && Math.hypot(p.chassis.x + 30, p.chassis.y + 30) < 15, screen()); m.stop();
        }
        fresh(15, true); p.pinpoint.fault = DeviceStatus.FAULT_X_POD_NOT_DETECTED; drive(4); check("Drive Check, the forward pod's wire is out: it says which one", says("Stopped. The Pinpoint says FAULT_X_POD_NOT_DETECTED") && Math.hypot(p.chassis.x + 30, p.chassis.y + 30) < 3, screen()); m.stop();
        double slow = Match.SLOW;
        for (int k = 0; k < 8; k++) {           // wheels that are hard to push, and slow loops or one very slow one. A guess isn't a speed
            fresh(17 + k, true); hard(); Match.SLOW = k < 4 ? 9 * k : slow; double when = 0.7 + 0.13 * k, t1 = k < 4 ? 99 : 0.05 * (k - 2); boolean[] did = {false}; p.place(-30, -30, 30); m.init(new DriveCheck(), 0.6, null); m.start(); m.run(0.2, null); double t0 = m.time();
            m.run(20, t -> { m.pad1.a = true; if (!did[0] && t1 < 9 && t - t0 > when) { did[0] = true; p.world.advance(t1); } }); m.pad1.a = false; m.run(0.2, null); double start = Settings.Drive.START_POWER;
            check("Drive Check, " + (k < 4 ? "loops " + 9 * k + " ms slower" : tests.Tele.f("one loop of %.2f s", t1)) + ": the right starting power", says("DONE. Saved.") && start > 0.14 && start < 0.18, start + " " + screen()); m.stop();
        }
        Match.SLOW = slow;
    }

    // ------------------------------------------------------------------ 8 Shot Tuner

    static final List<String> log = new ArrayList<>(); static double fastest;
    static void answer(String s) { press(b -> { if (s.equals("IN")) m.pad1.dpad_right = b; else if (s.equals("LONG")) m.pad1.dpad_up = b; else if (s.equals("SHORT")) m.pad1.dpad_down = b; else m.pad1.dpad_left = b; }); }
    /** Loads a ball, shoots it, and tells what it did. False if it doesn't count. */
    static boolean shoot(boolean mixedUp) {
        p.onBoard = 1; int before = p.shots.size(); Broken.pressA(); m.runUntil(14, () -> says("WHAT DID IT DO") || says("Press A to try again")); if (!says("WHAT DID IT DO")) { log.add("no shot"); return false; }
        double asked = (Double) Bot.get(m.op, "askedRpm"); fastest = Math.max(fastest, asked); m.run(1, null); if (p.shots.size() == before) { answer("no"); return false; }
        double[] s = p.shots.get(before); String saw = s[4] == 1 ? "IN" : s[3] > 1.5 && s[3] < 10 && Math.abs(s[2]) > 8 ? "side" : s[3] > 6 && s[3] < 90 ? "LONG" : "SHORT"; String said = !mixedUp ? saw : saw.equals("LONG") ? "SHORT" : saw.equals("SHORT") ? "LONG" : saw;
        log.add(tests.Tele.f("%.0f %s", asked, said)); answer(said); return !said.equals("side");
    }
    static void tuner(int seed, double error, double degrees, int mixedUpFrom) {
        fresh(seed, true); p.speedError = error; p.launchDegrees = degrees; p.setAlliance(true); p.weight = -1000; log.clear(); fastest = 0; Measured.put("Aim.ballSpeedOffset", 6); Measured.put("Aim.launchAnglePerRpm", 0.00001);
        p.place(-12.75, -61.4, 90); m.init(new TuneShots(), 0.8, null); m.start(); m.run(0.3, null); int n = 0;
        for (int i = 0; n < 6 && i < 14; i++) if (shoot(n >= mixedUpFrom)) n++;
        Broken.pressY(); if (hasServos || !hasTurret) p.place(-57.8, -57.8, 45); else p.place(-60, -61.4, 90); for (int i = 0; n < 12 && i < 14; i++) if (shoot(n >= mixedUpFrom)) n++; press(b -> m.pad1.start = b); m.run(0.3, null);
    }
    static void shotTuner() {
        int seed = 30; for (double[] ball : new double[][]{{0, 62}, {0.07, 66}, {-0.08, 58}, {-0.1, 66}, {0.02, 58}, {-0.04, 64}}) {
            tuner(seed++, ball[0], ball[1], 99); double sure = p.speedError; check(tests.Tele.f("8 Shot Tuner, the ball leaves %+.0f%% faster at %.0f degrees: saved, and nothing from a film gets added", 100 * sure, ball[1]), says("SAVED after") && !says("NOT SAVED") && AimSettings.ballSpeedOffset == 0 && AimSettings.launchAnglePerRpm == 0 && Math.abs(AimSettings.ballSpeedPerRpm / (0.085 * (1 + sure)) - 1) < 0.06, log + " " + tests.Tele.f("%.4f ", AimSettings.ballSpeedPerRpm) + screen()); m.stop();
            for (int from : new int[]{0, 6}) { tuner(seed++, ball[0], ball[1], from); check(tests.Tele.f("8 Shot Tuner, %+.0f%% and %.0f degrees, long and short mixed up from ball %d: nothing wrong gets saved, and never too fast", 100 * ball[0], ball[1], from + 1), (says("NOT SAVED") || Math.abs(AimSettings.ballSpeedPerRpm / (0.085 * (1 + ball[0])) - 1) < 0.06) && fastest <= 3400, log + " " + screen()); m.stop(); }
        }
        for (int balls = 0; balls < 2; balls++) {       // somebody only tries the buttons, and says IN every time
            fresh(48, true); p.setAlliance(true); p.place(-12.75, -61.4, 90); m.init(new TuneShots(), 0.8, null); m.start(); m.run(0.3, null); double was = Settings.Spots.STRAIGHT[0];
            for (int i = 0; i < 12; i++) { if (i == 6) Broken.pressY(); p.onBoard = balls; Broken.pressA(); m.runUntil(14, () -> says("WHAT DID IT DO")); m.run(0.5, null); answer("IN"); }
            press(b -> m.pad1.start = b); m.run(0.2, null); check("8 Shot Tuner, " + (balls == 0 ? "no balls" : "with balls") + ", and IN every time: nothing gets saved", says("NOT SAVED. All 12 went in?") && Settings.Spots.STRAIGHT[0] == was, screen()); m.stop();
        }
        fresh(50, true); p.setAlliance(true); p.place(-12.75, -61.4, 90); m.init(new TuneShots(), 0.8, null); m.start(); m.run(0.3, null); p.onBoard = 1; Broken.pressA(); m.run(1, null); Broken.pressY(); m.runUntil(14, () -> says("WHAT DID IT DO")); m.run(0.5, null); Broken.pressY(); Broken.pressB(); m.run(0.3, null);
        boolean asks = says("WHAT DID IT DO") && says("First say what that ball did, with the D-pad"); answer("IN"); m.run(0.2, null); check("8 Shot Tuner, circle and triangle while it asks: it keeps asking, and doesn't go to the next place", asks && says("close 1 of 6") && says("WALL: "), "asks " + asks + " " + screen()); m.stop();
    }

    // ------------------------------------------------------------------ TeleOp

    static void later() {
        for (String button : new String[]{"A", "X", "park"}) {
            java.util.function.Consumer<Boolean> it = b -> { if (button.equals("A")) m.pad1.a = b; else if (button.equals("X")) m.pad1.x = b; else m.clickDriveStick(b); };
            scene(60, true, -30, -40, 60, 4); m.run(0.3, null); p.pinpoint.fault = DeviceStatus.FAULT_NO_PODS_DETECTED; m.run(0.5, null); press(it); m.run(0.6, null); m.run(1, t -> m.driveY(0.5)); m.driveY(0); m.run(2, null); String mode = mode();
            double x = p.chassis.x, y = p.chassis.y; int shot = p.shot; p.pinpoint.fault = null; double[] far = {0}; m.run(4, t -> far[0] = Math.max(far[0], Math.hypot(p.chassis.x - x, p.chassis.y - y)));
            check("TeleOp, " + button + " while the position is out, and the driver takes over: it doesn't drive off later", mode.equals("DRIVE") && far[0] < 1 && p.shot == shot, tests.Tele.f("%s, then it moved %.1f and shot %d", mode, far[0], p.shot - shot)); m.stop();
        }
    }

    // ------------------------------------------------------------------ the Pinpoint's own plug is out at INIT, and then they push it in

    /** Without power it forgets which pod counts backward, how far apart they are, everything. */
    static void plug() {
        p.pinpoint.badUntil = p.world.t + 3; m.run(0, null);
    }
    static void plugIn() { while (p.world.t < p.pinpoint.badUntil) m.initStep(); p.pinpoint.blink(0.3); for (int i = 0; i < 100; i++) m.initStep(); }

    static void pluggedLate() {
        for (int side = 0; side < 2; side++) {
            Broken.reset(); Measured.forgetAll(); MatchMemory.forget(); p = newRobot(3); m = new Match(p); boolean red = side == 0; p.setAlliance(red); p.onBoard = 4; p.place(red ? -13 : 13, red ? -61.4 : 61.4, red ? 90 : 270); Try.garden(p, red); plug();
            org.firstinspires.ftc.teamcode.opmodes.MainAuto auto = new org.firstinspires.ftc.teamcode.opmodes.MainAuto(); Try.choose(m, auto, red, 2); boolean told = says("Position NOT ready"); plugIn(); boolean ready = says("Position ready"); m.start(); m.run(30, null);
            check("Auto, " + (red ? "red" : "blue") + ", the Pinpoint's plug gets pushed in during INIT: it still scores", told && ready && p.shot == 4 && p.hits >= 2 && Math.hypot(p.chassis.x - (red ? -56 : 56), p.chassis.y - (red ? 35 : -35)) < 5, tests.Tele.f("told %s, ready %s, shot %d, in %d, ends at (%.0f, %.0f)", told, ready, p.shot, p.hits, p.chassis.x, p.chassis.y)); m.stop();
        }
        Broken.reset(); Measured.forgetAll(); MatchMemory.forget(); p = newRobot(5); m = new Match(p); p.setAlliance(true); p.weight = -1000; p.onBoard = 4; p.place(-61.4, -61.4, 90); plug(); op = new org.firstinspires.ftc.teamcode.opmodes.MainTeleOp(); m.init(op, 0.5, null); plugIn();
        m.start(); m.run(0.3, null); m.run(1.5, t -> m.pad1.start = true); m.pad1.start = false; m.run(0.3, null); m.run(0.9, t -> { m.driveY(-0.8); m.driveX(0.9); }); m.driveY(0); m.driveX(0); m.run(0.5, null); Pose q = Bot.of(op).now.pose; double off = Math.hypot(q.x - p.chassis.x, q.y - p.chassis.y); Broken.pressA(); m.run(8, null);
        check("TeleOp, the Pinpoint's plug gets pushed in during INIT: it knows where it is, and A shoots all four", off < 2 && p.shot == 4 && p.hits >= 2, tests.Tele.f("off by %.1f, shot %d, in %d, ends at (%.0f, %.0f)", off, p.shot, p.hits, p.chassis.x, p.chassis.y)); m.stop();
        for (String button : new String[]{"A", "X"}) {          // the driver has to turn the robot, because AUTO_DRIVE is off, and the position is out for a moment
            scene(60, true, -25, -55, 170, 4); Settings.Switches.AUTO_DRIVE = false; m.run(0.3, null); press(b -> { if (button.equals("A")) m.pad1.a = b; else m.pad1.x = b; }); m.run(0.3, null); double t0 = m.time();
            m.run(6, t -> { double want = r.turret.getOutOfReach(); m.turnX(r.now.poseGood && Math.abs(want) < 0.03 ? 0 : -Math.signum(want) * Math.max(0.25, Math.min(0.5, Math.abs(want)))); p.pinpoint.fault = t - t0 > 0.15 && t - t0 < 0.65 ? DeviceStatus.FAULT_NO_PODS_DETECTED : null; }); m.turnX(0);
            check("TeleOp, AUTO_DRIVE off, " + button + " while the driver turns the robot, and the position is out for a moment: it still shoots", p.shot == 4, tests.Tele.f("mode %s, shot %d, in %d", mode(), p.shot, p.hits)); m.stop(); Settings.Switches.AUTO_DRIVE = true;
        }
    }

    public static void main(String[] a) throws Exception {
        Measured.file = TempFolder.measured(); Broken.rememberSettings(); String only = a.length > 0 ? a[0] : "";
        if ("position".contains(only)) positionCheck(); if ("drive".contains(only)) driveCheck(); if ("shots".contains(only)) shotTuner(); if ("later".contains(only)) later(); if ("plug".contains(only)) pluggedLate();
        System.out.println(passed + " passed, " + failed + " failed"); System.exit(0);
    }
}
