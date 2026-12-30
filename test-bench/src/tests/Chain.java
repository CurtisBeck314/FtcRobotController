package tests;

import org.firstinspires.ftc.teamcode.opmodes.*;
import org.firstinspires.ftc.teamcode.robot.*;
import bench.*;
import java.util.Locale;
import static tests.Tele.*;

/** Shows where every ball is while a program runs, a line each time something changes. "./java.sh tests.Chain auto 3" is Auto plan 3, "./java.sh tests.Chain b 0" is TeleOp's B with four balls it doesn't know about. */
public final class Chain {
    static String last = "";
    static void look(double t) {
        StringBuilder s = new StringBuilder(); s.append(String.format(Locale.US, "shot %d counted %d onboard %d of %d  intake %+.1f transfer %+.1f trigger %s", p.shot, r.balls.getShots(), r.balls.getOnBoard(), p.onBoard, p.intake.getPower(), p.transfer.getPower(), p.isGateOpen() ? "open" : "shut"));
        if (s.toString().equals(last)) return; last = s.toString(); StringBuilder q = new StringBuilder(); for (double[] b : p.chain) q.append(String.format(Locale.US, " %.1f(%.0f)", b[0], b[1]));
        System.out.printf(Locale.US, "%7.3f  %s  |%s | rpm %.0f missing %.0f%n", t, s, q, r.shooter.getWheel().getRpm(), r.shooter.getShotCounter().getMissing());
    }
    public static void main(String[] a) {
        org.firstinspires.ftc.teamcode.Settings.Position.CHECKED = true; org.firstinspires.ftc.teamcode.Settings.Switches.SAVE_LOG_FILES = false;
        if (a[0].equals("auto")) { int which = Integer.parseInt(a[1]); MatchMemory.forget(); p = newRobot(30 + which); p.setAlliance(true); double[] s = org.firstinspires.ftc.teamcode.Settings.Auto.START_FIRST; p.place(s[0], s[1], s[2]); p.onBoard = 4; if (which == 3) Try.garden(p, true); m = new Match(p); MainAuto auto = new MainAuto(); Try.choose(m, auto, true, which); r = Bot.of(auto); m.start(); m.run(30, Chain::look); m.stop(); }
        else { scene(31, true, -12.75, -55, 65, Integer.parseInt(a[1])); p.onBoard = 4; press(b -> m.pad1.b = b); m.run(6, Chain::look); }
    }
}
