package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.checks.TurretTune;
import org.firstinspires.ftc.teamcode.robot.*;
import java.util.*;
import static tests.Tune.*;
import static tests.People.*;

/** Hurried students, one plan each. args: what from to */
public class Hurry {
    static int good, warned, ripsTele, ripsTune, shots, hits, runs, notReady, stopped;
    static void sweeps(boolean marks, double right, double left) { for (int i = 0; i < 3; i++) { hand(left, marks); hand(right, marks); } }
    static void teleCount(double heading, boolean reboot) {
        if (reboot) { MatchMemory.turretDegrees = Double.NaN; g.setTurret(between(-3, 3)); }
        int s0 = p.shot, h0 = p.hits; tele(heading, 7); shots += p.shot - s0; hits += p.hits - h0; if (ripped()) ripsTele++;
    }
    public static void main(String[] args) throws Exception {
        Measured.file = TempFolder.measured(); Broken.rememberSettings(); String what = args[0]; int from = Integer.parseInt(args[1]), to = Integer.parseInt(args[2]); boolean v = Boolean.getBoolean("v");
        for (int seed = from; seed < to; seed++) {
            robot(seed); stops(); runs++; m.init(new TurretTune(), 1.2, null); m.start(); rest(0.3); double off = 0;
            switch (what) {
                case "right": sweeps(true, rightEnd, leftEnd); break;
                case "oneside": sweeps(true, between(-5, 5), leftEnd); break;
                case "littleright": sweeps(true, -between(15, 40), leftEnd); break;
                case "wrongfront": sweeps(true, rightEnd, leftEnd); off = (dice.nextBoolean() ? 1 : -1) * between(15, 44); break;
                case "nopass": sweeps(false, rightEnd, leftEnd); off = between(66, 118); break;
                case "nopassnear": sweeps(false, rightEnd, leftEnd); off = between(-33, 22); break;
                case "quarter": { sweeps(false, rightEnd, leftEnd); off = between(85, 95); break; }
            }
            hand(off + between(-0.8, 0.8), false); rest(0.4); cross(); String before = screen(); boolean ready = m.says("Then press TRIANGLE"); if (!ready) { notReady++; if (v) System.out.println("not ready " + seed + " " + before); m.stop(); continue; }
            boolean w = m.says("degrees away from where"); far(); go(300); boolean gd = m.says("GOOD. The turret is tuned"); String end = screen(); if (gd) good++; else stopped++; if (gd && w) warned++; if (ripped()) ripsTune++; String went = went(); m.stop(); p.broken.clear();
            if (gd) { double h = between(-180, 180); teleCount(h, args.length > 3); }
            if (v) System.out.println(f("seed %d off %.0f, %s | %s | Part 2 %s | %s | TeleOp %s ripped %s; INIT: %s", seed, off, before, end, went, numbers(), went(), ripped(), initSaid)); if (gd) m.stop();
        }
        System.out.println(f("%s: %d runs, not ready %d, GOOD %d (with the warning on the screen %d), stopped or not good %d, ripped in Tune %d, ripped in TeleOp %d; TeleOp shot %d, in %d", what, runs, notReady, good, warned, stopped, ripsTune, ripsTele, shots, hits));
    }
}
