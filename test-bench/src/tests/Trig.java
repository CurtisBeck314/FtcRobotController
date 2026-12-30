package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.checks.*;
import org.firstinspires.ftc.teamcode.robot.*;
import java.util.*;
import static tests.Tele.*;

/** Plays "Trigger Setup". */
public final class Trig {
    static void tap(java.util.function.Consumer<Boolean> b) { m.run(0.08, t -> b.accept(true)); b.accept(false); m.run(0.06, null); }
    static boolean at(double x) { return Math.abs(p.trigger.at - x) < 1e-6; }
    public static void main(String[] a) throws Exception {
        Measured.file = TempFolder.measured(); PretendRobot.realNumbers(); MatchMemory.forget(); PretendRobot.layout = 1;
        Settings.Trigger.OPEN = 0.5; Settings.Trigger.CLOSED = 1.0; Measured.rememberCode(); p = new PretendRobot(5); m = new Match(p); p.place(-12.75, -45, 90); double before = p.trigger.at; int told = p.trigger.commandsSent;
        m.init(new TriggerSetup(), 1.0, null); m.start(); m.run(1, null);
        tap(b -> m.pad1.dpad_up = b); tap(b -> m.pad1.a = b); m.run(0.5, null);
        check("Trigger Setup: nothing moves before the first button", p.trigger.commandsSent == told && p.trigger.at == before && Settings.Trigger.CLOSED == 1.0, p.trigger.commandsSent - told + " commands");
        tap(b -> m.pad1.y = b); m.run(1, null); check("...Triangle goes to OPEN", at(0.5), p.trigger.at + "");
        for (int i = 0; i < 4; i++) tap(b -> m.pad1.dpad_up = b); m.run(0.3, null); check("...four taps up: 0.540, and the servo follows", at(0.54) && Settings.Trigger.OPEN == 0.54, Settings.Trigger.OPEN + " servo " + p.trigger.at);
        tap(b -> m.pad1.dpad_left = b); tap(b -> m.pad1.dpad_left = b); m.run(0.3, null); check("...two tiny taps left: 0.536", at(0.536), Settings.Trigger.OPEN + "");
        m.run(1.5, t -> m.pad1.dpad_up = true); m.pad1.dpad_up = false; m.run(0.4, null); check("...holding it keeps going", Settings.Trigger.OPEN > 0.58 && Settings.Trigger.OPEN < 0.65, Settings.Trigger.OPEN + "");
        double open = Settings.Trigger.OPEN; tap(b -> m.pad1.x = b); m.run(1, null); check("...Square goes to CLOSED", at(1.0), p.trigger.at + "");
        tap(b -> m.pad1.dpad_up = b); m.run(0.2, null); check("...it can't go past 1", Settings.Trigger.CLOSED == 1.0, Settings.Trigger.CLOSED + "");
        for (int i = 0; i < 3; i++) tap(b -> m.pad1.dpad_down = b); m.run(0.4, null); check("...three taps down: 0.970", at(0.97), Settings.Trigger.CLOSED + "");
        tap(b -> m.pad1.a = b); m.run(1, null); check("...Cross flips to the other end", at(open), p.trigger.at + "");
        int sent = p.trigger.commandsSent; tap(b -> m.pad1.right_bumper = b); m.run(8, null); check("...R1 goes back and forth five times and stops where it was", at(open), p.trigger.commandsSent - sent + " commands");
        tap(b -> m.pad1.b = b); m.run(0.3, null); for (String s : m.screen) System.out.println("   | " + s);
        List<String> file = java.nio.file.Files.readAllLines(Measured.file.toPath()); String all = String.join("\n", file); check("...both are saved on the robot", all.contains("Trigger.CLOSED = 0.97") && all.contains("Trigger.OPEN = " + open), "");
        tap(b -> m.pad1.dpad_down = b); check("...after Circle the D-pad does nothing", Settings.Trigger.OPEN == open, "");
        m.stop();
        Match n = m = new Match(p); m.init(new OneBallButtons(), 0.5, null); m.start(); m.run(1, null); check("...and One Ball closes it to the new place", at(0.97), p.trigger.at + ""); m.stop();
        m = new Match(p); m.init(new TriggerSetup(), 0.5, null); m.start(); tap(b -> m.pad1.y = b); m.run(1.3, t -> m.pad1.back = true); m.pad1.back = false; m.run(1, null);
        check("...holding SHARE brings the old numbers back", Settings.Trigger.OPEN == 0.5 && Settings.Trigger.CLOSED == 1.0 && at(0.5), Settings.Trigger.OPEN + " " + Settings.Trigger.CLOSED); m.stop();
        System.exit(0);
    }
}
