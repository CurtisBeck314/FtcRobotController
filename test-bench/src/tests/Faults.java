package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.checks.*;
import org.firstinspires.ftc.teamcode.robot.*;
import java.util.*;
import static tests.Tele.*;

/** One Ball while one thing goes wrong. ./java.sh tests.Faults SCENE ROUNDS [joules] [number] [-Dshow=true]. The scenes are in main(). */
public final class Faults {
    static final boolean SHOW = Boolean.getBoolean("show");
    static int pickedUp, wrongRounds, falseBlame, rounds, taps, two, none, forgot, ghosts, notHolding, stopped; static Map<String, Integer> why = new TreeMap<>();
    /** Something that happens while it runs. */ static Runnable each = () -> { };
    static String step() { return Taps.step(); }
    static void say(String s) { if (SHOW) System.out.println(s); }
    static String lastWatched = "";
    static void run(double s) { double end = m.time() + s; while (m.time() < end - 1e-9) { m.run(0.001, null); each.run(); trace(); watchForGhosts(); climbMin = Math.min(climbMin, feel("climb")); climbMax = Math.max(climbMax, feel("climb")); } }
    static final boolean TRACE = Boolean.getBoolean("trace");
    static void trace() { if (!TRACE) return; String now = step() + " left " + One.get("left") + " unsure " + unsure() + " out " + One.get("outNow") + " in " + p.onBoard + " shot " + p.shot; if (!now.equals(lastWatched)) { System.out.println(f("    %7.3f %s  chain %s gate %.2f climb %.0f enc %s", m.time(), now, chain(), p.trigger.at, feel("climb"), ((Robot) One.get("robot")).transfer.hasEncoder())); lastWatched = now; } }
    static String unsure() { try { return "" + One.get("unsure"); } catch (RuntimeException e) { return "-"; } }
    static double fastest() { try { Object t = ((Robot) One.get("robot")).transfer; java.lang.reflect.Field x = t.getClass().getDeclaredField("fastest"); x.setAccessible(true); return x.getDouble(t); } catch (Exception e) { throw new RuntimeException(e); } }
    static double feel(String name) { try { Object t = One.get("feeler"); java.lang.reflect.Field x = t.getClass().getDeclaredField(name); x.setAccessible(true); return x.getDouble(t); } catch (Exception e) { throw new RuntimeException(e); } }
    static int ghostsFelt; static boolean feeling; static final ArrayDeque<String> lately = new ArrayDeque<>(); static final boolean DUMP = Boolean.getBoolean("dump");
    /** Did it just feel a ball, though none went out in the last 0.35 seconds? */
    static void watchForGhosts() {
        Robot r = (Robot) One.get("robot"); boolean now = !Double.isNaN(feel("feltAt")); double ago = p.shots.isEmpty() ? 99 : p.world.t - p.shots.get(p.shots.size() - 1)[0];
        if (DUMP) { lately.add(f("      %7.3f %-6s dt %.3f lost %7.0f hub says %5.0f really %5.0f pretend %5.0f power %.2f volts %.2f missing %4.0f climb %3.0f", m.time(), step(), r.getDt(), r.shooter.getWheel().getLostRpm(), r.now.wheelRawRpm, p.wheelRpm(), r.now.wheelRpm, r.now.shooterPower, r.now.batteryVolts, feel("missing"), feel("climb"))); if (lately.size() > 45) lately.remove(); }
        if (now && !feeling && ago > 0.35) { ghostsFelt++; say(f("    GHOST: it feels a ball at %.3f in %s, but the last one went out %.1f s ago", m.time(), step(), ago)); if (DUMP) { for (String s : lately) System.out.println(s); lately.clear(); } } feeling = now;
    }
    static double climbMin = 1e9, climbMax = -1e9;
    static String chain() { StringBuilder t = new StringBuilder(); for (double[] b : p.chain) t.append(f("%.1f ", b[0])); return t.toString(); }
    static boolean until(String what, double seconds) { double end = m.time() + seconds; while (m.time() < end && !step().matches(what)) run(0.001); return step().matches(what); }
    static void tap(java.util.function.Consumer<Boolean> b) { b.accept(true); run(0.08); b.accept(false); run(0.03); }
    static void cross() { tap(b -> m.pad1.a = b); }
    static void circle() { tap(b -> m.pad1.b = b); }
    static void triangle() { tap(b -> m.pad1.y = b); }
    static String last() { return One.get("lastResult").toString(); }
    static String whyNow() { return One.get("why").toString(); }
    /** One tap, and then wait until it's READY or off again. Returns how many came out. */
    static int shoot(String what) {
        int before = p.shot, had = p.onBoard; double at = m.time(); cross(); until("OPEN|IDLE|DONE", 4); until("READY|IDLE|DONE", 40); int n = p.shot - before; taps++; if (n > 1) two++; if (n == 0) { none++; if (had == 0) ghosts++; }
        say(f("  [fastest %.0f] %s: tap gave %d of %d, now %s, left %s unsure %s, %.1f s | %s | %s", fastest(), what, n, had, step(), One.get("left"), unsure(), m.time() - at, last(), whyNow())); return n;
    }
    static void done(String what) {
        run(1); rounds++; if (p.onBoard > 0) forgot++; if (whyNow().contains("DIDN'T HOLD")) notHolding++; else if (whyNow().startsWith("Press") || whyNow().contains("wheel")) stopped++;
        if (!whyNow().isEmpty()) why.merge(whyNow(), 1, Integer::sum); each = () -> { };
    }
    /** A wire that can come loose. The hub's count stands still while it's out, and goes on from there when it touches again. No jump. */
    static final class Wire implements FakeMotor.Load { boolean on = true; double a, sign = 1; public double step(double torque, double dt) { if (on) a += sign * p.transferSpin.w * dt; return speed(); } public double angle() { return a; } public double speed() { return on ? p.transferSpin.w : 0; } }
    static Wire wire; static void realWire() { wire = new Wire(); p.lf.wireFrom = new FakeMotor(new FakeHub(p.world), "wire", p.transfer.spec, wire, 1); }
    static void begin(int seed, double joules) { each = () -> { }; Taps.begin(seed); p.ballJoules = joules; p.transferTimes = Double.parseDouble(System.getProperty("times", "5")); p.transferGrip = Double.parseDouble(System.getProperty("grip", "150")); p.gapSlow = Double.parseDouble(System.getProperty("gapslow", "15")); }
    static void sum(String what) { System.out.println(f("%s: %d rounds, %d taps, two %d, nothing %d (%d of those were empty), forgot some in %d rounds, NOT HOLDING %d, other stops %d, rounds with something wrong %d, blames the trigger for nothing %d. %s", what, rounds, taps, two, none, ghosts, forgot, notHolding, stopped, wrongRounds, falseBlame, why)); System.err.println(f("the feeler's climb went from %.0f to %.0f RPM per second, ghosts %d", climbMin, climbMax, ghostsFelt)); }

    public static void main(String[] a) {
        int n = Integer.parseInt(a[1]); double x = a.length > 2 ? Double.parseDouble(a[2]) : 1.6; double y = a.length > 3 ? Double.parseDouble(a[3]) : 0;
        for (int seed = 1; seed <= n; seed++) {
            Random d = new Random(seed * 7919L); d.nextDouble(); say("seed " + seed); double z = y;
            switch (a[0]) {
                case "joules": begin(seed, x); Taps.fill(4); cross(); until("READY|IDLE|DONE", 14); for (int i = 0; i < 8 && step().equals("READY"); i++) { run(0.3); shoot("tap"); } done(""); break;
                case "wire": {     // the encoder's wire falls out while it waits for tap number y
                    begin(seed, x); Taps.fill(4); cross(); until("READY|IDLE", 14);
                    for (int i = 0; i < 8 && step().equals("READY"); i++) { run(0.3); if (i == (int) y) { p.lf.wireFallsOut(); say("  the wire falls out"); } shoot("tap"); } done(""); break; }
                case "five": begin(seed, x); Taps.fill(4); p.onBoard = 5; cross(); until("READY|IDLE", 14); for (int i = 0; i < 9 && step().equals("READY"); i++) { run(0.3); shoot("tap"); } done(""); break;
                case "three": begin(seed, x); Taps.fill(3); cross(); until("READY|IDLE", 14); for (int i = 0; i < 9 && step().equals("READY"); i++) { run(0.3); shoot("tap"); } done(""); break;
                case "early": {    // Cross right after ball four rolled in
                    begin(seed, x); tap(b -> m.pad1.right_bumper = b); double next = m.time() + 0.8; int given = 0; while (p.onBoard < 4 && m.time() < 15) { run(0.004); if (given < 4 && m.time() > next && p.floor.isEmpty()) { p.floor.add(new double[]{p.chassis.x + 10 * Math.cos(p.chassis.h), p.chassis.y + 10 * Math.sin(p.chassis.h)}); given++; next = m.time() + 1.2; } }
                    run(y); int had = p.onBoard, thinks = ((Robot) One.get("robot")).balls.getOnBoard(); cross(); say(f("  %d in it, it counted %d, now %s", had, thinks, step())); until("READY|IDLE", 14); for (int i = 0; i < 9 && step().equals("READY"); i++) { run(0.3); shoot("tap"); } done(""); break; }
                case "triangle": { begin(seed, x); Taps.fill(4); cross(); until("READY|IDLE", 14); for (int i = 0; i < (int) y; i++) { run(0.3); shoot("tap"); } int s = p.shot; double at = m.time(); triangle(); until("ALL", 3); until("READY|IDLE", 40); say(f("  triangle gave %d, %d in it, now %s, left %s, %.1f s | %s", p.shot - s, p.onBoard, step(), One.get("left"), m.time() - at, last())); for (int i = 0; i < 9 && step().equals("READY"); i++) { run(0.3); shoot("after"); } done(""); break; }
                case "lastcircle": { begin(seed, x); Taps.fill(4); cross(); until("READY|IDLE", 14); for (int i = 0; i < 3; i++) { run(0.3); shoot("tap"); } int b4 = p.shot; cross(); while (p.shot == b4 && m.time() < 60) run(0.01); run(y > 0 ? y : 0.8); String was = step(); circle(); run(1); say("  circle in " + was + ", in it " + p.onBoard + ", now " + step()); tap(b -> m.pad1.right_bumper = b); run(0.5); if (step().equals("PICK_UP") && p.onBoard == 0) pickedUp++; say(f("  seed %d: circle in %s after the last ball. Then R1: %s, balls really in it %d, screen: %s", seed, was, step(), p.onBoard, String.join(" / ", m.screen.subList(0, Math.min(3, m.screen.size()))))); done(""); break; }
                case "stall": {    // a loop that takes y seconds, somewhere in each tap
                    begin(seed, x); Taps.fill(4); cross(); until("READY|IDLE", 14);
                    for (int i = 0; i < 9 && step().equals("READY"); i++) { run(0.3); double when = m.time() + 0.45 + 1.5 * d.nextDouble(); boolean[] did = {false}; each = () -> { if (!did[0] && m.time() > when) { did[0] = true; say(f("    stall in %s, chain %s", step(), chain())); p.world.advance(z); } }; shoot("tap"); each = () -> { }; } done(""); break; }
                case "once": {         // the hub doesn't answer for y seconds, only once, in the first tap while the transfer pushes. Then everything is fine again
                    begin(seed, x); Taps.fill(4); cross(); until("READY|IDLE", 14); double when = 0.05 + 0.25 * d.nextDouble(); double[] at = {-1, 0};
                    for (int i = 0; i < 9 && step().equals("READY"); i++) { run(0.3); if (i == 0) each = () -> { if (at[0] < 0 && step().equals("PUSH")) at[0] = m.time(); if (at[1] == 0 && at[0] > 0 && m.time() > at[0] + when) { at[1] = 1; say(f("    hub quiet in %s, chain %s", step(), chain())); p.hub2.silence(z); } }; shoot("tap"); each = () -> { }; } done(""); break; }
                case "waiting": {      // one message to the hub gets lost (y seconds) while it stands at READY, once in the whole round
                    begin(seed, x); Taps.fill(4); cross(); until("READY|IDLE", 14); double when = m.time() + 0.1 + 2.5 * d.nextDouble(); boolean[] did = {false};
                    each = () -> { if (!did[0] && m.time() > when) { did[0] = true; say(f("    hub quiet in %s, chain %s", step(), chain())); p.hub2.silence(z); } }; run(1 + 2 * d.nextDouble());
                    for (int i = 0; i < 9 && step().equals("READY"); i++) { run(0.3); shoot("tap"); } done(""); break; }
                case "quiet": {
                    begin(seed, x); Taps.fill(4); cross(); until("READY|IDLE", 14);
                    for (int i = 0; i < 9 && step().equals("READY"); i++) { run(0.3); double when = m.time() + 0.45 + 1.5 * d.nextDouble(); boolean[] did = {false}; each = () -> { if (!did[0] && m.time() > when) { did[0] = true; say(f("    hub quiet in %s, chain %s", step(), chain())); p.hub2.silence(z); } }; shoot("tap"); each = () -> { }; } done(""); break; }
                case "wirerandom": {   // the wire falls out at any moment of tap number y
                    begin(seed, x); Taps.fill(4); cross(); until("READY|IDLE", 14);
                    for (int i = 0; i < 9 && step().equals("READY"); i++) { run(0.3); if (i == (int) y) { double when = m.time() + 1.6 * d.nextDouble(); boolean[] did = {false}; each = () -> { if (!did[0] && m.time() > when) { did[0] = true; p.lf.wireFallsOut(); say(f("    wire out in %s, chain %s", step(), chain())); } }; } shoot("tap"); } done(""); break; }
                case "loose": {        // it's loose: every push it's out for a moment
                    begin(seed, x); Taps.fill(4); cross(); until("READY|IDLE", 14); double[] flip = {m.time()}; realWire(); each = () -> { if (m.time() > flip[0]) { flip[0] = m.time() + 0.05 + z * d.nextDouble(); wire.on = !wire.on; } };
                    for (int i = 0; i < 9 && step().equals("READY"); i++) { run(0.3); shoot("tap"); } done(""); break; }
                case "quick": {        // six balls roll at it, y seconds apart. Somebody taps until it's empty
                    begin(seed, x); tap(b -> m.pad1.right_bumper = b); double next = m.time() + 0.8; int given = 0; double end = m.time() + 9; while (m.time() < end && !step().equals("IDLE")) { run(0.004); if (given < 6 && m.time() > next) { p.floor.add(new double[]{p.chassis.x + 10 * Math.cos(p.chassis.h), p.chassis.y + 10 * Math.sin(p.chassis.h)}); given++; next = m.time() + y * (0.8 + 0.4 * d.nextDouble()); } }
                    run(1); p.floor.clear(); say(f("  %d in it, it counted %d, now %s", p.onBoard, ((Robot) One.get("robot")).balls.getOnBoard(), step())); cross(); until("READY|IDLE", 14); for (int i = 0; i < 9 && step().equals("READY"); i++) { run(0.3); shoot("tap"); } done(""); break; }
                case "backward": begin(seed, x); realWire(); p.lf.wireFrom.mounted = 1; wire.sign = -1; Taps.fill(4); cross(); until("READY|IDLE", 14); for (int i = 0; i < 8 && step().equals("READY"); i++) { run(0.3); shoot("tap"); } done(""); break;
                case "caught": begin(seed, x); Taps.fill(4); cross(); until("READY|IDLE", 14); for (int i = 0; i < (int) y; i++) { run(0.3); shoot("tap"); } p.trigger.speed = 0; for (int i = 0; i < 9 && step().equals("READY"); i++) { run(0.3); shoot("caught"); } if (SHOW) for (String t : m.screen) System.out.println("     | " + t); done(""); break;
                case "restart": {      // STOP after y taps, a new program, and R1 instead of cross: more balls roll in
                    begin(seed, x); Taps.fill(4); cross(); until("READY|IDLE", 14); for (int i = 0; i < (int) y; i++) { run(0.3); shoot("tap"); } m.stop(); m.run(0, null); m = new Match(p); m.init(new OneBallButtons(), 0.5, null); m.start(); run(0.5); say("  new program, in it " + p.onBoard);
                    Taps.fill(4); say(f("  %d in it, it counted %d, now %s, %s", p.onBoard, ((Robot) One.get("robot")).balls.getOnBoard(), step(), whyNow())); if (step().equals("PICK_UP")) { tap(b -> m.pad1.right_bumper = b); run(0.5); } cross(); until("READY|IDLE", 14); for (int i = 0; i < 9 && step().equals("READY"); i++) { run(0.3); shoot("tap"); } done(""); break; }
                case "panic": {        // y taps, triangle, circle a moment later, cross again
                    begin(seed, x); Taps.fill(4); cross(); until("READY|IDLE", 14); for (int i = 0; i < (int) y; i++) { run(0.3); shoot("tap"); } triangle(); run(2.2 * d.nextDouble()); String was = step(); circle(); run(1); say(f("  circle in %s, in it %d, it counted %d", was, p.onBoard, ((Robot) One.get("robot")).balls.getOnBoard())); if (p.onBoard == 0) { rounds++; break; } cross(); until("READY|IDLE", 14); for (int i = 0; i < 9 && step().equals("READY"); i++) { run(0.3); shoot("tap"); } done(""); break; }
                case "anywhere": {     // ONE stall of y seconds in the whole round, at any moment. -Dkind=gap: a loop takes that long. -Dkind=quiet: the hub doesn't answer
                    boolean gap = "gap".equals(System.getProperty("kind", "quiet")); String only = System.getProperty("in", "");
                    begin(seed, x); Taps.fill(4); cross(); until("READY|IDLE", 14); double when = only.isEmpty() ? m.time() + 14 * d.nextDouble() : -1, wait = 0.3 * d.nextDouble(); int skip = d.nextInt(3); boolean[] did = {false}; double[] in = {-1}; int[] seen = {0}; String[] was = {""};
                    int forced = p.forced; each = () -> { String now = step(); if (!now.equals(was[0])) { was[0] = now; if (now.matches(only)) { seen[0]++; in[0] = m.time(); } else in[0] = -1; }
                        if (!did[0] && (when > 0 ? m.time() > when : seen[0] > skip && in[0] > 0 && m.time() > in[0] + wait)) { did[0] = true; say(f("    %s in %s, chain %s", gap ? "stall" : "hub quiet", step(), chain())); if (gap) p.world.advance(z); else p.hub2.silence(z); } };
                    String bad = ""; for (int i = 0; i < 9 && step().equals("READY"); i++) { run(0.5); int had = p.onBoard, got = shoot("tap"); if (got != 1) bad += got + " of " + had + ", "; }
                    boolean blames = whyNow().contains("DIDN'T HOLD") && p.forced == forced; if (blames) falseBlame++; if (!bad.isEmpty() || p.onBoard > 0) wrongRounds++; done(""); break; }
                case "numbers": {      // the wheel's numbers are y times what they should be (tuned on another day)
                    begin(seed, x); String which = System.getProperty("which", "KV"); if (which.equals("KV")) Settings.Shooter.KV *= y; else if (which.equals("KS")) Settings.Shooter.KS *= y; else Settings.Shooter.KA *= y;
                    Taps.fill(4); cross(); double t0 = m.time(); until("READY|IDLE|DONE", 24); say(f("  %s after %.1f s: %s", step(), m.time() - t0, whyNow())); for (int i = 0; i < 8 && step().equals("READY"); i++) { run(0.3); shoot("tap"); } done(""); break; }
                case "onemotor":       // the power wire of one of the two wheel motors is out
                    begin(seed, x); Taps.fill(4); (y == 1 ? p.helper : p.shooter).powerPlugged = false; cross(); until("READY|IDLE|DONE", 24); say(f("  %s, %.0f RPM: %s", step(), p.wheelRpm(), whyNow())); for (int i = 0; i < 8 && step().equals("READY"); i++) { run(0.3); shoot("tap"); } done(""); break;
                case "encoder":        // the wheel's encoder wire is out from the start (y = 0), or falls out before tap number y
                    begin(seed, x); Taps.fill(4); if (y == 0) p.shooter.wireFallsOut(); cross(); until("READY|IDLE|DONE", 24); say(f("  %s, %.0f RPM: %s", step(), p.wheelRpm(), whyNow())); for (int i = 0; i < 8 && step().equals("READY"); i++) { run(0.3); if (y == i + 1) p.shooter.wireFallsOut(); shoot("tap"); } done(""); break;
                case "slowtrigger": begin(seed, x); Taps.fill(4); p.trigger.speed = y; cross(); until("READY|IDLE", 14); for (int i = 0; i < 8 && step().equals("READY"); i++) { run(0.3); shoot("tap"); } done(""); break;
                case "rub": begin(seed, x); Taps.fill(4); p.wheel.rubNm = y; cross(); until("READY|IDLE|DONE", 24); for (int i = 0; i < 8 && step().equals("READY"); i++) { run(0.3); shoot("tap"); } done(""); break;
                case "volts": begin(seed, x); Taps.fill(4); p.world.battery.restVolts = y; cross(); until("READY|IDLE|DONE", 24); for (int i = 0; i < 8 && step().equals("READY"); i++) { run(0.3); shoot("tap"); } done(""); break;
                case "wait": begin(seed, x); Taps.fill(4); cross(); until("READY|IDLE|DONE", 24); for (int i = 0; i < 8 && step().equals("READY"); i++) { run(y); shoot("tap"); } done(""); break;
            }
        }
        sum(String.join(" ", a) + " wire " + Taps.WIRE + " slow " + Match.SLOW);
        // Never two at once. Now and then a tap gives nothing or one stays in it, and then the screen asks about it.
        boolean wheel = why.toString().contains("The wheel doesn't hold"), stops = a[0].equals("onemotor") || a[0].equals("rub");
        boolean good = stops ? wheel && stopped == rounds && notHolding == 0 : a[0].equals("lastcircle") ? pickedUp == rounds : two == 0 && none - ghosts <= Math.max(1, taps / 30) && forgot <= Math.max(1, rounds / 8) && notHolding == 0 && rounds == n;
        System.out.println((good ? "PASS" : "FAIL") + "  One Ball, " + String.join(" ", a) + System.getProperty("in", "") + System.getProperty("kind", "") + tests.Tele.f("   (%d rounds, %d taps, %d doubles, %d nothing, %d left one in it)", rounds, taps, two, none, forgot)); System.exit(0);
    }
}
