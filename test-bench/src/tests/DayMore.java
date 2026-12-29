package tests;
import bench.*;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.aim.*;
import org.firstinspires.ftc.teamcode.checks.*;
import org.firstinspires.ftc.teamcode.robot.*;
import static tests.Day.*;
/** The same day, but with things done wrong, twice, out of order or halfway. */
final class DayMore {
    static void go(String s) {
        if (s.startsWith("leftAt,")) {     // the turret stayed where the last match left it, and then the battery got swapped
            p.turretSpin.a = Math.toRadians(Double.parseDouble(s.split(",")[1])) * p.turretGear; p.turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER); p.turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); return; }
        switch (s) {
            case "front": m.init(new org.firstinspires.ftc.teamcode.opmodes.MainAuto(), 0.5, null); p.turretSpin.a = 0; p.turretSpin.w = 0; for (int i = 0; i < 9; i++) m.tap(g -> g.a = true, g -> g.a = true); m.tap(g -> g.a = false, g -> g.a = false); say("   turned to the front, held A: " + m.says("FRONT.")); m.stop(); break;
            case "turretHalf": begin(new TurretCheck(), "7 Turret Check, stopped halfway"); hand(2); tapA(); hand(46); tap(b -> m.pad1.x = b); hand(20); m.stop(); p.world.advance(1); p.broken.clear(); break;
            case "tunerHalf": begin(new ShooterTuner(), "2 Shooter Tuner, B halfway"); tapA(); m.run(6, null); tap(b -> m.pad1.b = b); screen("B"); end(); break;
            case "shotsWrong": {    // loaded 3 but said 4, then Y, then three good ones
                carry(-12.75, -45, 90); begin(new CountShots(), "3 Count Shots, wrong number first"); for (int r = 0; r < 4; r++) { p.onBoard = r == 0 ? 3 : 4; tapA(); m.run(1, null); m.runUntil(12, () -> m.says("A (cross) = shoot")); screen("round " + r); if (r == 0) { tap(b -> m.pad1.y = b); screen("Y"); } } end(); break; }
            case "wheels": {        // pushed by hand in part 1 and 2, then 6 Drive Check with the wheels the wrong way around
                carry(0, 0, 0); begin(new PositionCheck(), "5 Position Check, pushed by hand"); for (int part = 0; part < 2; part++) { for (int again = 0; again < 3 && !m.says("GOOD."); again++) { tapA(); double end = p.world.t + 2; while (p.world.t < end) { if (part == 0) p.chassis.x += 0.2; else p.chassis.y += 0.2; m.run(0.01, null); } tapA(); say("   " + m.screen); } if (part == 0) { m.screen.clear(); tap(b -> m.pad1.dpad_down = b); m.screen.removeIf(q -> q.contains("GOOD.")); } }
                end(); carry(-20, -20, 45); begin(new DriveCheck(), "6 Drive Check"); double x = p.chassis.x, y = p.chassis.y; m.run(6, t -> m.pad1.a = true); m.pad1.a = false; screen("6 Drive Check, robot really moved " + Math.round((p.chassis.x - x) * 0.707 + (p.chassis.y - y) * 0.707) + " in forward"); end(); break; }
            case "tuneObey": {      // press Y whenever the screen says (Y)
                carry(-12.75, -61.4, 90); p.setAlliance(true); p.weight = -1000; begin(new TuneShots(), "8 Shot Tuner, press Y every time it says (Y)");
                for (int ball = 0; ball < 20 && !m.says("Done! Press START"); ball++) { if (m.says("Now the farther place (Y)")) { tap(b -> m.pad1.y = b); if (m.says("CORNER:")) carry(-61.4, -61.4, 90); say("   Y -> " + m.screen.get(1)); } shootOne(); }
                tap(b -> m.pad1.start = b); m.run(0.3, null); screen("START"); end(); break; }
            case "tuneStand": {     // no field yet: the practice stand
                carry(-12.75, -16.5 - 42, 90); p.setAlliance(true); p.weight = -1000; begin(new TuneShots(), "8 Shot Tuner, practice stand"); while (!m.says("PRACTICE STAND:")) tap(b -> m.pad1.y = b); screen("stand");
                for (int ball = 0; ball < 7; ball++) shootOne(); screen("after the close ones"); m.pad1.right_trigger = 1; m.runUntil(20, () -> m.says("opening: 60 inches")); m.pad1.right_trigger = 0; p.place(-12.75, -16.5 - 60, 90); for (int ball = 0; ball < 9 && !m.says("Done!"); ball++) shootOne(); screen("all"); tap(b -> m.pad1.start = b); m.run(0.3, null); screen("START"); end(); break; }
        }
    }
    static void shootOne() {
        p.onBoard = 1; int before = p.shots.size(); tapA(); double limit = m.time() + 9; while (!m.says("WHAT DID IT DO") && !m.says("A (cross) = shoot") && m.time() < limit) m.run(0.1, null); m.run(1, null); if (p.shots.size() == before) { say("   no ball. " + m.screen); tap(b -> m.pad1.dpad_left = b); return; }
        double[] s = p.shots.get(before); String saw = s[4] == 1 ? "IN" : s[3] > 1.5 && s[3] < 10 && Math.abs(s[2]) > 5 ? "side" : s[3] > 6 && s[3] < 90 ? "LONG" : "SHORT"; if (Math.abs(s[2]) > 9) saw = "side"; say(f("   %.0f rpm, %.1f right, %.1f up: %s  turret %.0f", s[1], s[2], s[3], saw, Math.toDegrees(p.turretAngle())));
        if (saw.equals("IN")) tap(b -> m.pad1.dpad_right = b); else if (saw.equals("LONG")) tap(b -> m.pad1.dpad_up = b); else if (saw.equals("SHORT")) tap(b -> m.pad1.dpad_down = b); else tap(b -> m.pad1.dpad_left = b);
    }
}
