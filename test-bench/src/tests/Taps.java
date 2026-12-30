package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.checks.*;
import org.firstinspires.ftc.teamcode.robot.*;
import java.util.*;
import static tests.Tele.*;

/** Plays "One Ball" with somebody's thumbs on the buttons, on a robot that feeds like the real one. */
public final class Taps {
    static void tap(java.util.function.Consumer<Boolean> b) { m.run(0.08, t -> b.accept(true)); b.accept(false); m.run(0.03, null); }
    static String step() { return One.step(); }
    static boolean until(String what, double seconds) { double end = m.time() + seconds; while (m.time() < end && !step().matches(what)) m.run(0.005, null); return step().matches(what); }
    static boolean off() { return p.intake.real() == 0 && p.transfer.real() == 0 && p.shooter.real() == 0 && p.helper.real() == 0; }
    static boolean WEAK = !"no".equals(System.getProperty("weak")), WIRE = !"no".equals(System.getProperty("wire"));
    /** It feeds like the real one. */
    static void real(PretendRobot p) { p.gaps = true; p.transferTimes = 5; p.transferGrip = 150; p.transferFrom = 12.5; p.pushesWheel = true; p.weakTrigger = WEAK; p.transfer.encoderPlugged = false; p.lf.encoderPlugged = false; if (WIRE) p.lf.wireFrom = p.transfer; }
    static void begin(long seed) {
        if (m != null) m.stop(); Measured.file = TempFolder.measured(); shooterTuned(); PretendRobot.realNumbers(); MatchMemory.forget(); PretendRobot.layout = 1;
        p = new PretendRobot(seed); real(p); m = new Match(p); p.place(-12.75, -45, 90); m.init(new OneBallButtons(), 0.5, null); m.start();
    }
    /** R1, and balls roll in. */
    static void fill(int balls) {
        tap(b -> m.pad1.right_bumper = b); double next = m.time() + 0.8, end = m.time() + 12; int given = 0;
        while (m.time() < end && step().matches("PICK_UP|FREE|UNJAM") && (given < balls || p.onBoard < balls)) { m.run(0.005, null); if (given < balls && m.time() > next && p.floor.isEmpty()) { p.floor.add(new double[]{p.chassis.x + 10 * Math.cos(p.chassis.h), p.chassis.y + 10 * Math.sin(p.chassis.h)}); given++; next = m.time() + 1.2; } }
        m.run(1, null);
    }
    static void cross() { tap(b -> m.pad1.a = b); }
    public static void main(String[] a) throws Exception {
        for (long seed = 1; seed <= 3; seed++) {
            begin(seed); m.run(2, null); check("One Ball: after PLAY everything is off", off() && step().equals("IDLE"), step());
            fill(4); check("...R1 picks up four and then stops by itself", p.onBoard == 4 && step().equals("IDLE") && off(), p.onBoard + " " + step()); double t = m.time();
            cross(); m.run(2, null); check("...Cross warns first, the wheel is still off", step().equals("COUNT_DOWN") && off(), step()); check("...then READY", until("READY", 4), step());
            String each = ""; boolean right = true; double slowest = 0;
            for (int i = 0; i < 4; i++) { int before = p.shot; double at = m.time(); cross(); until("OPEN", 1); boolean ok = until("READY|IDLE", 9); each += (p.shot - before) + " "; right &= ok && p.shot == before + 1; slowest = Math.max(slowest, m.time() - at); m.run(0.5, null); }
            check("...four taps, exactly one ball each time", right, each + f(", slowest tap to READY %.1f s", slowest)); m.run(1, null); check("...then everything is off", off() && step().equals("IDLE") && p.onBoard == 0, step() + " " + p.onBoard);
            if (seed == 1) for (String s : m.screen) System.out.println("   | " + s);
        }
        begin(4); fill(4); cross(); until("READY", 9); int s0 = p.shot; for (int i = 0; i < 5; i++) tap(b -> m.pad1.a = b); m.run(8, null); check("Five quick taps: it does one and remembers one more", p.shot - s0 == 2 && step().equals("READY"), p.shot - s0 + " " + step());
        begin(5); fill(4); cross(); until("READY", 9); cross(); until("PUSH", 3); m.run(0.05, null); tap(b -> m.pad1.b = b); check("Circle in the middle of a push: everything off", off() && step().equals("IDLE"), step()); int s1 = p.shot; m.run(2, null);
        check("...and nothing goes out after that", p.shot - s1 <= 1 && off(), p.shot - s1 + " after"); int had = p.onBoard; cross(); check("...Cross starts it again", until("READY", 12), step()); boolean one = true; String gave = ""; for (int i = 0; i < had; i++) { int b4 = p.shot; cross(); until("OPEN", 1); until("READY|IDLE", 9); one &= p.shot == b4 + 1; gave += p.shot - b4 + " "; m.run(0.4, null); } check("...and still one ball for every tap", one, had + " were left, now " + p.onBoard + ", the taps gave " + gave);
        begin(6); fill(4); cross(); until("READY", 9); int s2 = p.shot; tap(b -> m.pad1.y = b); until("IDLE|READY", 12); check("Triangle: all of them", p.shot - s2 == 4, p.shot - s2 + "");
        begin(7); fill(2); check("Only two balls in it", p.onBoard == 2, ""); cross(); until("READY", 9); boolean two = true; for (int i = 0; i < 2; i++) { int b4 = p.shot; cross(); until("OPEN", 1); until("READY|IDLE", 9); two &= p.shot == b4 + 1; m.run(0.4, null); } check("...two taps, one each", two, "");
        begin(8); m.run(0.5, null); p.trigger.speed = 0; p.trigger.at = 0.5; fill(4); m.run(1, null); boolean told = String.join(" ", m.screen).contains("TRIGGER"); check("The trigger doesn't close: it stops and says so before there are balls everywhere", told && off(), step() + ", " + p.shot + " rolled through, " + p.onBoard + " still in it"); for (String s : m.screen) if (s.contains("TRIGGER")) System.out.println("   | " + s);
        begin(9); fill(4); p.trigger.speed = 0; p.trigger.at = 0.5; cross(); until("READY", 9); cross(); m.run(9, null); check("The trigger lets go after the picking up: it stops after the second ball that slips out, and says so", off() && String.join(" ", m.screen).contains("TRIGGER"), step() + " " + p.shot + " shot"); for (String s : m.screen) System.out.println("   | " + s);
        begin(10); fill(4); p.wheel.rubNm = 50; cross(); m.run(3.0, null); double worst = 0, on = 0; for (int i = 0; i < 400; i++) { m.run(0.005, null); if (!off()) on += 0.005; } check("A ball stuck in the wheel: the wheel motors turn off within 0.7 s", on < 0.7 && off() && String.join(" ", m.screen).contains("stuck"), f("%.2f s", on));
        begin(11); fill(4); m.run(0.3, t -> m.pad1.left_bumper = true); m.run(2.5, t -> m.pad1.left_bumper = true); m.pad1.left_bumper = false; m.run(1, null); check("L1 pushes them out the front, and the count is zero", p.shot == 0 && String.join(" ", m.screen).contains("Balls in it: 0") && off(), p.onBoard + " left in it");
        begin(12); fill(4); cross(); until("READY", 9); m.run(47, null); check("Nobody presses anything for 45 s: the wheel turns off", off() && step().equals("IDLE"), step());
        begin(13); fill(4); cross(); until("READY", 9); cross(); until("PUSH", 3); p.hub2.silence(0.3); m.run(4, null); check("Hub 2 goes quiet in the middle of a push: still not more than one ball, and it carries on", p.shot <= 1 && until("READY", 9), p.shot + " " + step());
        for (int i = 0; i < 6; i++) {       // the wrong gamepad, or a thumb on OPTIONS. Circle has to stop it anyway
            boolean options = i % 2 == 0; String name = new String[]{"One Ball", "Shooter Tuner", "Count Shots"}[i / 2];
            begin(14 + i); if (i < 2) { fill(4); cross(); until("READY", 9); }
            else { m.stop(); p.world.advance(1); p.onBoard = 4; m = new Match(p); m.init(i < 4 ? new ShooterTuner() : new CountShots(), 0.5, null); m.start(); m.run(0.2, null); cross(); m.runUntil(12, () -> !off()); m.run(0.5, null); }
            boolean ran = !off(); m.pad1.start = options; tap(b -> (options ? m.pad1 : m.pad2).b = b); m.pad1.start = false; m.run(0.1, null);
            check("Circle " + (options ? "with OPTIONS held" : "on gamepad 2") + " stops " + name, ran && off(), "ran before: " + ran);
        }
        System.out.println(passed + " passed, " + failed + " failed"); System.exit(0);
    }
}
