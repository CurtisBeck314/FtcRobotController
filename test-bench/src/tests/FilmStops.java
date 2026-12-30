package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.checks.*;
import org.firstinspires.ftc.teamcode.robot.*;
import java.util.*;
import static tests.Tele.*;

/** Circle and cross in Film Shots: in every step, and while it finishes by itself. The screen says what cross does, so it has to do that. */
public final class FilmStops {
    static String screen() { return String.join(" / ", m.screen); }
    static void push(java.util.function.Consumer<Boolean> b) { m.run(0.1, t -> b.accept(true)); b.accept(false); m.run(0.1, null); }
    static void circle() { push(b -> m.pad1.b = b); } static void cross() { push(b -> m.pad1.a = b); }
    static boolean off() { return Taps.off(); }
    static double saved() { double[] s = SmallFile.load("film-shots.txt", 2); return s == null ? 0 : s[0]; }
    public static void main(String[] a) throws Exception {
        Measured.file = TempFolder.measured();
        // 1. It finishes by itself (the wheel can't get there, with four balls in it), and somebody presses circle while it pushes them out
        Film.start(3, 1.5); Film.until("COUNT_DOWN", 60); p.wheel.rubNm = 0.12; Film.until("OUT|DONE|STOPPED", 20); String first = screen(); m.run(0.5, null); circle(); String said = screen(); int had = p.onBoard;
        cross(); m.run(2, null); check("Film Shots, circle while it's finishing (the wheel was too slow): cross does what the screen says", !One.step().equals("STOPPED"), "it says: " + said + " ||| after cross: step " + One.step() + ", " + p.onBoard + " of " + had + " balls still in it ||| before circle: " + first); m.stop();
        // 2. The battery is empty after a round, and somebody presses circle while the intake wiggles
        Film.start(4, 1.5); Film.until("OUT", 90); p.world.battery.restVolts = 11.5; Film.until("SIGNAL|DONE", 30); String step = One.step(), reason = screen(); circle(); said = screen(); cross(); m.run(2, null);
        check("Film Shots, circle during the signal (the battery is low): the screen still says what to do", !One.step().equals("STOPPED") || !said.contains("starts over"), step + ", it said: " + reason + " ||| after circle: " + said + " ||| after cross: " + One.step()); m.stop();
        // 2b. All six rounds are done, and somebody presses circle because it still wiggles
        Film.start(5, 1.5); while (!One.step().matches("DONE|STOPPED|SIGNAL")) Film.until("SIGNAL|DONE|STOPPED", 60); reason = screen(); circle(); said = screen(); cross(); m.run(2, null);
        check("Film Shots, circle during the signal after all six rounds: the screen tells the truth", !One.step().equals("STOPPED") || !said.contains("starts over"), "it said: " + reason + " ||| after circle: " + said + " ||| after cross: " + One.step()); m.stop();
        // 3. Circle in every step, then cross: everything off, then the same round again
        for (String at : new String[]{"PICK_UP", "COUNT_DOWN", "SPIN_UP", "SEAT", "READY", "OPEN", "PUSH", "FREE", "LOOK", "CLEAR", "OUT", "PAUSE"}) for (int k = 0; k < 2; k++) {
            Film.start(10 + k, 1.5); Film.until(at, 60); m.run(k == 0 ? 0 : 0.15, null); if (!One.step().equals(at)) Film.until(at, 60); int round = (Integer) One.get("round"); circle(); boolean off = off(); String text = screen(); m.run(2, null); off &= off(); cross(); String now = One.step(); Film.until("SPIN_UP|DONE|STOPPED", 60); int next = (Integer) One.get("round");
            check("Film Shots, circle in " + at + " " + k + ", then cross", off && text.contains("Cross (A) pushes the balls out and starts over") && now.equals("OUT") && One.step().equals("SPIN_UP") && next == round && p.onBoard == 4, f("off %s, after cross %s, then %s with %d balls, round %d then %d, %s", off, now, One.step(), p.onBoard, round + 1, next + 1, m.screen.get(m.screen.size() - 5))); m.stop();
        }
        System.out.println(passed + " passed, " + failed + " failed"); System.exit(0);
    }
}
