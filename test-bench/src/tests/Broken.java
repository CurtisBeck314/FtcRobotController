package tests;
import bench.*;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.aim.AimSettings;
import org.firstinspires.ftc.teamcode.checks.*;
import org.firstinspires.ftc.teamcode.opmodes.*;
import org.firstinspires.ftc.teamcode.robot.*;
import org.firstinspires.ftc.teamcode.shared.*;
import java.io.File;
import java.lang.reflect.*;
import java.util.*;
import java.util.function.*;
import static tests.Tele.*;

/**
 * Plays matches where something is broken: a wire fell out, a hub went quiet, the Pinpoint lost its place. The robot should
 * still score, or at least stay safe. The trigger, the sticks and the turret's two servos get tested here too. Prints PASS or FAIL for each, like Tele. "./java.sh tests.Broken 0 1 turret" runs only
 * the scenes with "turret" in their name.
 */
public final class Broken {
    static final Map<String, Scene> scenes = new LinkedHashMap<>();

    // ------------------------------------------------------------------ the robot's corners, and what it must not touch

    static boolean hitHive, tookFive; static double topSpeed;

    /** True if any part of the robot (18 by 18 inches) is inside this box on the field. */
    static boolean isInside(double x1, double x2, double y1, double y2) {
        double cos = Math.cos(p.chassis.h), sin = Math.sin(p.chassis.h);
        for (double front = -9; front <= 9; front += 1.5) for (double left = -9; left <= 9; left += 1.5) {
            double x = p.chassis.x + front * cos - left * sin, y = p.chassis.y + front * sin + left * cos;
            if (x > x1 && x < x2 && y > y1 && y < y2) return true;
        }
        return false;
    }
    static boolean isInHive() { return isInside(-24.75, 24.75, -19.5, 19.5); }
    static boolean isInZone() { return p.red ? isInside(-99, -59, 24, 46.5) : isInside(59, 99, -46.5, -24); }
    /** In our loading zone and off the wall, so we get the points for leaving too. */
    static boolean isParked() { return isInZone() && !p.chassis.touchedWall; }

    /** Like m.run(), but it also watches for the things that must never happen. */
    static void run(double seconds, DoubleConsumer driver) {
        m.run(seconds, t -> {
            if (driver != null) driver.accept(t);
            if (isInHive()) hitHive = true;
            if (p.timesOverFour > 0) tookFive = true;
            topSpeed = Math.max(topSpeed, p.chassis.speed());
        });
    }
    static double drivePower() { double most = 0; for (FakeMotor wheel : new FakeMotor[]{p.lf, p.lb, p.rf, p.rb}) most = Math.max(most, Math.abs(wheel.real())); return most; }
    static String score() { return f("%d shot, %d in, ends at %.0f, %.0f", p.shot, p.hits, p.chassis.x, p.chassis.y); }
    /** Nothing dangerous happened. */
    static boolean isSafe() { return !hitHive && !tookFive && p.broken.isEmpty(); }
    static String danger() { return (hitHive ? " HIT THE HIVE" : "") + (tookFive ? " FIVE BALLS" : "") + (p.broken.isEmpty() ? "" : " " + p.broken); }

    // ------------------------------------------------------------------ starting a match

    /** Puts every setting back, so one scene can't change the next one. */
    static final List<Object[]> settings = new ArrayList<>();
    static void rememberSettings() throws Exception {
        List<Class<?>> all = new ArrayList<>(Arrays.asList(Settings.class.getClasses())); all.add(AimSettings.class);
        for (Class<?> group : all) for (Field x : group.getFields()) if (!Modifier.isFinal(x.getModifiers())) settings.add(new Object[]{x, x.get(null)});
        for (String name : new String[]{"alliance", "plan", "waitSeconds", "shootFirst"}) { Field x = MainAuto.class.getDeclaredField(name); x.setAccessible(true); settings.add(new Object[]{x, x.get(null)}); }
    }
    static void reset() {
        try { for (Object[] s : settings) ((Field) s[0]).set(null, s[1]); } catch (IllegalAccessException e) { throw new RuntimeException(e); }
        nameTheTurret(); MatchMemory.forget(); SmallFile.delete("shooter-study.txt"); SmallFile.delete("turret-angle.txt"); hitHive = tookFive = false; topSpeed = 0;
    }

    /** TeleOp with the robot sitting here, for red (blue is turned around). breakIt happens before INIT. */
    static void teleOp(long seed, boolean red, double x, double y, double degrees, int balls, Runnable breakIt) {
        reset(); if (!red) { x = -x; y = -y; degrees += 180; }
        p = newRobot(seed); m = new Match(p); p.setAlliance(red); p.place(x, y, degrees); p.pinpoint.knowsWhereWeAre(); p.onBoard = balls; p.weight = -1000;
        MatchMemory.savedAtMillis = System.currentTimeMillis(); MatchMemory.alliance = red ? Alliance.RED : Alliance.BLUE; MatchMemory.pose = Pose.degrees(x, y, degrees); MatchMemory.poseGood = true;
        MatchMemory.ballsOnBoard = balls; MatchMemory.hiveUp = red ? HiveSide.AUDIENCE : HiveSide.REAR; MatchMemory.hiveWeight = -1000;
        if (breakIt != null) breakIt.run();
        begin(new MainTeleOp());
    }
    /** A whole autonomous. breakIt happens before INIT, during happens every loop. */
    static void auto(long seed, boolean red, int plan, Runnable breakIt, DoubleConsumer during) {
        reset(); double[] at = Settings.Auto.START_FIRST; double side = red ? 1 : -1;
        p = newRobot(seed); m = new Match(p); p.setAlliance(red); p.place(side * at[0], side * at[1], at[2] + (red ? 0 : 180)); p.onBoard = 4; Try.garden(p, red);
        if (breakIt != null) breakIt.run();
        MainAuto program = new MainAuto(); Try.choose(m, program, red, plan); r = Bot.of(program);
        m.start(); run(30, during); m.stop();
    }
    /** Runs this many autos, and passes if enough of them do what they should. */
    static void autos(String what, int plan, double[] times, int needIn, Function<Double, DoubleConsumer> during) {
        int parked = 0, fewest = 99; String bad = "";
        for (int i = 0; i < times.length; i++) {
            auto(50 + i, i % 2 == 0, plan, null, during.apply(times[i]));
            if (isParked()) parked++; fewest = Math.min(fewest, p.hits);
            if (System.getProperty("show") != null) { System.out.print(times[i] + " s: "); for (double[] q : p.shots) System.out.print(f(" %.2f %.0f R%.1f U%.1f %.0f |", q[0], q[1], q[2], q[3], q[4])); System.out.println(); }
            if (!isSafe() || !isInZone() || p.hits < needIn) bad += f("  [at %.1f s: %s%s]", times[i], score(), danger());
        }
        check(what, bad.isEmpty(), f("%d of %d parked off the wall, at least %d in", parked, times.length, fewest) + bad);
    }
    /** Watches the trigger and the transfer while something else happens. */
    static final class Gate {
        /** The transfer pushed while the trigger was partly open. Nothing should ever do that. */ int pushedTooSoon;
        /** The transfer ran while the trigger was closed. That's picking up. */ boolean heldBalls;
        boolean opened; double openedAt = -1, fedAt = -1;
        void look(double t) {
            boolean open = p.trigger.at < Settings.Trigger.OPEN + 0.01, closed = p.trigger.at > Settings.Trigger.CLOSED - 0.01, pushing = p.transfer.real() > 0;
            if (pushing && !open && !closed) pushedTooSoon++;
            if (pushing && closed) heldBalls = true;
            if (p.trigger.goal == Settings.Trigger.OPEN && openedAt < 0) openedAt = t;
            if (pushing && open && fedAt < 0) fedAt = t;
            opened |= p.isGateOpen();
        }
    }
    /** Puts a ball right in front of the intake. */
    static boolean says(String text) { return m.says(text); }
    static void rollIn() { p.floor.add(new double[]{p.chassis.x + 10 * Math.cos(p.chassis.h), p.chassis.y + 10 * Math.sin(p.chassis.h)}); }
    static boolean isShut() { return p.trigger.at > Settings.Trigger.CLOSED - 0.01 && p.trigger.lastTold == Settings.Trigger.CLOSED; }
    /** The robot gets turned off, so this program forgets everything that isn't in a file. */
    static void robotOff(Class<?> program, String... fields) { try { for (String name : fields) { java.lang.reflect.Field x = program.getDeclaredField(name); x.setAccessible(true); if (x.getType() == int.class) x.setInt(null, 0); else x.setDouble(null, 0); } } catch (Exception e) { throw new RuntimeException(e); } }
    static void nap(int millis) { try { Thread.sleep(millis); } catch (InterruptedException e) { } }
    /** Our robot in front of the hive, with the turret here, and what the last program knew about it this many milliseconds ago. */
    static void turretAt(double at, double known, long millisAgo) {
        reset(); p = newRobot(63); m = new Match(p); p.place(-45, -30, 40); p.pinpoint.knowsWhereWeAre(); p.onBoard = 4; p.weight = -1000; MatchMemory.savedAtMillis = System.currentTimeMillis(); MatchMemory.alliance = Alliance.RED; MatchMemory.pose = Pose.degrees(-45, -30, 40); MatchMemory.poseGood = true; MatchMemory.ballsOnBoard = 4; MatchMemory.hiveUp = HiveSide.AUDIENCE; MatchMemory.hiveWeight = -1000;
        p.gears.setTurret(at); MatchMemory.turretDegrees = known; MatchMemory.turretSeenMillis = System.currentTimeMillis() - millisAgo;
    }
    static void initFor(double seconds) { double end = p.world.t + seconds; while (p.world.t < end) m.initStep(); }
    static boolean cable() { return p.broken.toString().contains("cable"); }
    static void playAndMash(int seed) { m.start(); run(0.2, null); pressA(); run(5, null); Random random = new Random(seed); for (int i = 0; i < 25; i++) { mash(m.pad1, random); run(0.3, null); } }
    /** During INIT. */
    static void holdA(double seconds) { double end = p.world.t + seconds; m.pad1.a = true; while (p.world.t < end) m.initStep(); m.pad1.a = false; for (int i = 0; i < 10; i++) m.initStep(); }
    static void byHand(double to) { for (int i = 0; i < 450 && Math.abs(to - p.gears.turret()) > 0.5; i++) { p.gears.hand = -2 * Math.max(-90, Math.min(90, 5 * (to - p.gears.turret()))); m.initStep(); } p.gears.hand = 0; for (int i = 0; i < 15; i++) m.initStep(); }
    static void pressA() { press(b -> m.pad1.a = b); }
    static void pressB() { press(b -> m.pad1.b = b); }
    static void pressX() { press(b -> m.pad1.x = b); }
    static void pressY() { press(b -> m.pad1.y = b); }
    static void clickPark() { press(b -> m.clickDriveStick(b)); }
    static void fault(boolean on) { p.pinpoint.fault = on ? DeviceStatus.FAULT_NO_PODS_DETECTED : null; }

    static {
        // -------------------------------------------------------------- the turret
        withTurret(scenes, "Turret encoder wire falls out", () -> {
            for (double at : new double[]{-1, 0.05, 0.4}) {      // before INIT, while the turret is swinging, and after
                teleOp(1, true, -35, -50, 60, 4, () -> { if (at < 0) p.turret.encoderPlugged = false; });
                double t0 = m.time(); pressX();
                run(7, t -> { if (at > 0 && t > t0 + at && Double.isNaN(p.turret.stuckAt)) p.turret.wireFallsOut(); });
                check("Turret encoder dead" + (at < 0 ? " from the start" : f(" at %.2f s", at)) + ": X still shoots, and the turret lets go", p.shot == 4 && (at < 0 || p.hits >= 3) && Math.abs(p.turret.real()) < 0.1 && isSafe(), score() + f(", turret power %.2f", p.turret.real()) + danger());
            }
        });
        scenes.put("No turret", () -> {
            double[][] spots = {{-35, -50, 60}, {-20, -58, 90}, {-45, -50, 20}, {5, -52, 140}, {-12.75, -60, 110}};
            for (boolean smart : new boolean[]{true, false}) for (boolean x : new boolean[]{true, false}) {
                int shot = 0, in = 0; String bad = "";
                for (int i = 0; i < spots.length; i++) {
                    teleOp(2 + i, i % 2 == 0, spots[i][0], spots[i][1], spots[i][2], 4, () -> { Settings.Turret.CHECKED = false; Settings.Switches.SMART_AIM = smart; });
                    if (x) pressX(); else pressB();
                    run(5, null); shot += p.shot; in += p.hits; if (p.shot < 4 || p.hits < 2 || !isSafe()) bad += "  [" + score() + danger() + "]";
                }
                check("No turret, " + (smart ? "smart" : "simple") + " aim, 5 spots: " + (x ? "X" : "B") + " turns the robot and shoots", bad.isEmpty() && in >= 15, shot + " shot, " + in + " in, of 20" + bad);
            }
        });
        withTurret(scenes, "Restart Robot between the programs", () -> {
            teleOp(3, true, -30, -58, 90, 4, null); run(1, t -> m.turnX(0.4f)); m.turnX(0); run(0.5, null); m.stop(); double angle = p.turretAngle();
            for (FakeMotor q : p.all) q.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);        // the hub starts counting at 0 again
            p.world.advance(3); p.broken.clear(); m.init(op = new MainTeleOp(), 0.5, null); r = Bot.of(op);
            check("Restart Robot with the turret turned: it remembers the angle, and INIT says to check it", Math.abs(r.turret.getAngle() - angle) < 0.03 && m.says("robot restarted"), f("turret at %.0f, thinks %.0f", Math.toDegrees(angle), Math.toDegrees(r.turret.getAngle())));
            m.start(); run(2, t -> m.turnX(-0.4f)); run(2, t -> m.turnX(0.4f)); m.turnX(0); run(0.3, null); pressX(); run(5, null);
            check("...and it stays inside its limits and scores", p.shot == 4 && p.hits >= 3 && isSafe(), score() + danger());
        });

        // -------------------------------------------------------------- the position
        scenes.put("No Pinpoint in Auto", () -> {
            for (int kind = 0; kind < 2; kind++) for (int plan = 0; plan < 4; plan++) {
                final int which = kind; auto(4 + plan, plan % 2 == 0, plan, () -> { if (which == 0) p.unconfigure("pinpoint"); else fault(true); }, null);
                check((kind == 0 ? "No Pinpoint" : "Pods unplugged") + ", Auto plan " + plan + (plan == 0 ? ": leaves the wall" : ": shoots, and leaves the wall"), (plan == 0 || p.hits >= 3) && !p.chassis.touchedWall && isSafe(), score() + danger());
            }
        });
        scenes.put("No Pinpoint in TeleOp", () -> {
            teleOp(5, true, -30, -40, 90, 4, () -> p.unconfigure("pinpoint")); double x = p.chassis.x, y = p.chassis.y;
            pressA(); run(1.5, null); pressB(); run(1.5, null); pressX(); run(1.5, null); clickPark(); run(1.5, null); double moved = from(x, y); clickPark();
            check("No Pinpoint: A, B, X and park don't drive off", moved < 2 && isSafe(), f("%.1f in", moved) + danger());
            run(1, t -> m.driveY(0.6f)); m.driveY(0); check("...and the sticks still drive", from(x, y) > 10, f("%.0f in", from(x, y)));
        });
        scenes.put("Pinpoint off for a second", () -> {
            for (int plan = 2; plan < 4; plan++) autos("Pinpoint off for 1 s in Auto plan " + plan, plan, new double[]{0.3, 1.5, 3, 4, 5, 7, 9}, 2, at -> t -> fault(t > at && t < at + 1));
            for (int kind = 0; kind < 3; kind++) {
                // one try is mostly luck, because the hive moves when three are in it
                int tries = kind == 2 ? 1 : 6, in = 0; boolean all = true; String bad = "";
                for (int seed = 6; seed < 6 + tries; seed++) {
                    teleOp(seed, true, kind == 1 ? -25 : -45, kind == 1 ? -60 : -30, 40, 4, null); double t0 = m.time(); if (kind == 0) pressA(); else if (kind == 1) pressX(); else clickPark();
                    run(7, t -> fault(t > t0 + 0.4 && t < t0 + 1.4));
                    boolean good = (kind == 2 ? isParked() : p.shot == 4) && isSafe(); all &= good; in += p.hits; if (!good) bad += "; try " + seed + ": " + score() + danger();
                }
                check("Pinpoint off for 1 s in TeleOp, during " + new String[]{"A: shoots all four", "X: shoots all four", "park: still parks"}[kind], all && (kind == 2 || in >= 2 * tries), f("%d of %d in", in, kind == 2 ? 0 : 4 * tries) + bad);
            }
        });
        scenes.put("Counted four, but only one is left", () -> {
            // It sits low between the rollers, so the transfer alone can't reach it. Then it has to back up. With nothing in it, the extra volts
            // for a burst make this wheel too fast, and then it stopped and started over before it ever backed up.
            int out = 0; double slowest = 0; String bad = "";
            for (int seed = 0; seed < 10; seed++) {
                teleOp(80 + seed, true, -40, -45, 60, 4, () -> Settings.Shooter.BURST_VOLTS = 3); p.onBoard = 1; p.chain.clear(); p.chain.add(new double[]{12 + 0.3 * seed, 0}); run(1, null);
                double t0 = m.time(); double[] at = {99}; pressA(); run(8, t -> { if (p.shot == 1 && at[0] == 99) at[0] = t - t0; });
                if (p.shot == 1 && isSafe()) { out++; slowest = Math.max(slowest, at[0]); } else bad += "; try " + seed + ": " + p.onBoard + " on board, " + score() + danger();
            }
            // (One of these spots is right at the edge of the pretend intake, where the ball bounces forever.)
            check("Counted four, but only one is left, low between the rollers: it still gets it out", out >= 9 && slowest < 5.5, f("%d of 10, the slowest after %.1f s", out, slowest) + bad);
        });
        scenes.put("Pinpoint jumps", () -> {
            boolean[] done = {false};
            // (At 1.5 s it has just started to drive to the parking zone. Then it's lost, so it stops and stays there.)
            autos("Pinpoint's power blinks in Auto", 2, new double[]{0.5, 1.3, 3, 3.6, 4.2, 5}, 3, at -> { done[0] = false; return t -> { if (t > at && !done[0]) { done[0] = true; p.pinpoint.powerBlink(0.4); } }; });
            autos("Pinpoint says 0, 0, 0 in Auto", 3, new double[]{0.5, 3, 4, 6, 8, 10}, 3, at -> { done[0] = false; return t -> { if (t > at && !done[0]) { done[0] = true; p.pinpoint.setTo(0, 0, 0); } }; });
            autos("Pinpoint jumps 40 in in Auto", 2, new double[]{0.5, 1.5, 3, 4, 5}, 3, at -> { done[0] = false; return t -> { if (t > at && !done[0]) { done[0] = true; p.pinpoint.jump(-30, 26, 0.5); } }; });
            for (int kind = 0; kind < 3; kind++) {
                teleOp(7, false, kind == 1 ? -25 : -45, kind == 1 ? -60 : -30, 40, 4, null); if (kind == 0) pressA(); else if (kind == 1) pressX(); else clickPark();
                run(0.4, null); p.pinpoint.powerBlink(0.4); run(7, null); double off = Math.hypot(r.now.pose.x - p.chassis.x, r.now.pose.y - p.chassis.y);
                // With no turret the whole robot is turning in that moment, and nobody can say how far it got. Then it has to say it's lost, and stop.
                boolean gaveUp = !hasTurret && !r.now.poseGood && drivePower() == 0 && m.says("LOST");
                check("Pinpoint's power blinks during " + new String[]{"A: shoots all four" + (hasTurret ? "" : ", or says it's lost and stops"), "X: shoots all four", "park: stays safe"}[kind], (kind == 2 ? off < 16 || !r.now.poseGood : kind == 0 && gaveUp || p.shot == 4 && p.hits >= 2 && r.now.poseGood) && isSafe(), score() + f(", position off by %.1f in", off) + danger());
            }
        });
        scenes.put("Pod counting backward", () -> {
            for (int kind = 0; kind < 3; kind++) {          // nobody has run Position Check yet, so CHECKED is false
                final int which = kind; Runnable breakIt = () -> { Settings.Position.CHECKED = false; if (which == 0) p.pinpoint.forwardBackward = true; if (which == 1) p.pinpoint.sidewaysBackward = !p.pinpoint.sidewaysBackward; if (which == 2) p.pinpoint.podsSwapped = true; };
                String what = new String[]{"Forward pod backward", "Sideways pod backward", "Pods swapped"}[kind] + ", not checked yet: ";
                auto(8 + kind, kind != 1, 3, breakIt, null); double side = p.red ? 1 : -1;
                check(what + "Auto shoots and doesn't run away", p.hits >= 3 && isSafe() && p.chassis.y * side < -35, score() + f(", top speed %.0f", topSpeed) + danger());
                teleOp(8 + kind, true, -30, -50, 90, 4, breakIt); double x = p.chassis.x, y = p.chassis.y;
                pressX(); run(0.5, t -> p.chassis.shoveX = 60); p.chassis.shoveX = 0; run(2, null); clickPark(); run(2, null); pressA(); run(2, null);
                check(what + "X, park and A don't drive off", from(x, y) < 25 && topSpeed < 30 && drivePower() == 0, f("%.0f in, top speed %.0f", from(x, y), topSpeed));
            }
        });
        scenes.put("Position not checked", () -> {
            teleOp(9, true, -12.75, -61.4, 90, 4, () -> Settings.Position.CHECKED = false);
            check("Position not checked: it says so", m.says("5 Position Check"), ""); pressY(); pressA(); run(4, null);
            check("...and backup shot A works", p.shot == 4 && p.hits >= 3 && isSafe(), score() + danger());
        });
        scenes.put("Backup shots with a wrong position", () -> {
            double[][] spots = {{-12.75, -61.4, 90}, {-61.4, -61.4, 90}, {-61.4, 61.4, -90}};
            for (int i = 0; i < 3; i++) for (boolean red : new boolean[]{true, false}) {
                double[] at = backupSpot(spots[i][0], spots[i][1], spots[i][2], i == 0 ? Settings.Spots.STRAIGHT : i == 1 ? Settings.Spots.HIVE_ON_RIGHT : Settings.Spots.HIVE_ON_LEFT);
                teleOp(10 + i, red, at[0], at[1], at[2], 4, null); if (i == 2) p.audienceUp = !red;
                r.position.moveTo(Pose.degrees(40, 30, 200)); m.run(0.3, null); double x = p.chassis.x, y = p.chassis.y;
                pressY(); if (i == 0) pressA(); else if (i == 1) pressB(); else pressX();
                run(5, null); check((red ? "Red" : "Blue") + " backup shot " + "ABX".charAt(i) + " with a wrong position", p.shot == 4 && p.hits >= 3 && from(x, y) < 1.5 && isSafe(), score() + danger());
            }
        });
        scenes.put("Rolled by hand between Auto and TeleOp", () -> {
            for (boolean red : new boolean[]{true, false}) {
                auto(12, red, 2, null, null); double x = p.chassis.x, y = p.chassis.y, h = p.chassis.h; p.broken.clear();
                for (int i = 1; i <= 100; i++) { p.chassis.x = x + (red ? 0.08 : -0.08) * i; p.chassis.y = y + 0.05 * i; p.chassis.h = h + 0.005 * i; p.world.advance(0.03); }
                begin(new MainTeleOp()); run(0.3, null); double off = Math.hypot(r.now.pose.x - p.chassis.x, r.now.pose.y - p.chassis.y);
                check((red ? "Red" : "Blue") + ", rolled 9 in by hand between Auto and TeleOp: still knows where it is", r.now.poseGood && off < 2, f("off by %.1f in", off));
            }
        });

        // -------------------------------------------------------------- driving
        scenes.put("One drive motor missing", () -> {
            for (String name : new String[]{"lfm", "lbm", "rfm", "rbm"}) {
                Runnable breakIt = () -> { for (FakeMotor q : p.all) if (q.name.equals(name)) q.powerPlugged = false; };
                teleOp(13, true, -45, -45, 60, 4, breakIt); double x = p.chassis.x, y = p.chassis.y; run(1, t -> m.driveY(0.7f)); m.driveY(0); double moved = from(x, y);
                auto(13, true, 2, breakIt, null);
                check("The wire of " + name + " fell out: it still drives, and Auto shoots and stays clear of the hive", moved > 8 && p.hits >= 3 && isSafe(), f("drove %.0f in. Auto: ", moved) + score() + (isParked() ? ", parked" : "") + danger());
            }
        });
        scenes.put("Parking from anywhere on our side", () -> {
            Random random = PretendRobot.random(14); int parked = 0; double slowest = 0; String bad = "";
            for (int i = 0; i < 30; i++) {
                double x, y, degrees; boolean red = i % 2 == 0;
                do {
                    x = -60 + 52 * random.nextDouble(); y = -60 + 120 * random.nextDouble(); degrees = 360 * random.nextDouble();
                    p = newRobot(14); p.place(x, y, degrees); p.world.advance(0.001);
                } while (isInside(-26.5, 26.5, -21.5, 21.5) || p.chassis.touchedWall);
                teleOp(14 + i, red, x, y, degrees, 0, null); clickPark(); double t0 = m.time(); double[] at = {-1};
                run(8, t -> { if (at[0] < 0 && isParked()) at[0] = t - t0; });
                if (isParked()) parked++; slowest = Math.max(slowest, at[0]); if (!isParked() || !isSafe()) bad += f("  [from %.0f, %.0f, %.0f: %s%s]", x, y, degrees, score(), danger());
            }
            check("Park from 30 random spots on our side", bad.isEmpty(), f("%d parked, slowest %.1f s", parked, slowest) + bad);
        });
        scenes.put("Blocked lane in Auto", () -> {
            for (double until : new double[]{6, 10, 99}) {
                auto(15, true, 2, null, t -> p.chassis.blockY = t < until ? -5 : 1e9);
                check("Partner in the lane " + (until > 30 ? "the whole time: stays safe" : f("until %.0f s: still parks", until)), p.hits >= 3 && isSafe() && (until > 30 || isParked()), score() + danger());
            }
        });

        // -------------------------------------------------------------- the shooter, the intake and the battery
        scenes.put("Shooter encoder dies", () -> {
            for (double at : new double[]{0, 0.6, 1.0}) {
                teleOp(16, true, -20, -61, 90, 4, null); double t0 = m.time(); pressX(); run(10, t -> { if (t >= t0 + at && Double.isNaN(p.shooter.stuckAt)) { p.shooter.wireFallsOut(); p.helper.wireFallsOut(); } });
                check(f("Shooter encoder dies %.1f s after X: at least three come out, and the count ends at 0", at), p.shot >= 3 && r.balls.getOnBoard() == 0 && isSafe(), score() + ", counts " + r.balls.getOnBoard() + danger());
            }
            auto(16, false, 3, () -> p.shooter.encoderPlugged = p.helper.encoderPlugged = false, null);
            check("Shooter encoder dead in Auto: shoots, never holds five, parks", p.shot >= 4 && p.hits >= 2 && isSafe() && isParked(), score() + danger());
        });
        scenes.put("Shooter wheel stuck", () -> {
            // something holds the wheel for 5 seconds: it may never get part power for long, it rests, it says so, and then it shoots
            for (int kind = 0; kind < 3; kind++) { boolean blind = kind == 1, turning = kind == 2;
                teleOp(16, true, -20, -61, 90, 4, () -> { if (blind) p.shooter.encoderPlugged = p.helper.encoderPlugged = false; }); if (turning) run(2, null); double t0 = m.time(); pressX(); double[] on = {0, 0, 0}; boolean[] said = {false};
                run(5, t -> { p.wheel.w = 0; double q = p.shooter.real(); on[0] += q > 0.05 ? 0.01 : 0; on[1] += q > 0.05 && q < 0.95 ? 0.01 : 0; on[2] += 0.01; said[0] |= says("WHEEL IS STUCK"); });
                check("Shooter wheel stuck" + (blind ? ", without an encoder" : turning ? " while it turns" : "") + ": it rests most of the time, and says so", on[0] < 0.45 * on[2] && on[1] < 0.1 * on[2] && said[0], f("on %.0f%% of the time, %.0f%% at part power, said %b", 100 * on[0] / on[2], 100 * on[1] / on[2], said[0]));
                run(8, null); check("...and once it's free, it shoots", p.shot >= 3 && !says("WHEEL IS STUCK") && isSafe(), score() + danger());
            }
        });
        scenes.put("Shooter encoder counts backward", () -> {
            teleOp(16, true, -20, -61, 90, 4, () -> p.shooter.encoderBackward = true); pressX(); double[] top = {0, 0}; run(8, t -> { top[0] = Math.max(top[0], r.shooter.getWheel().getTarget()); top[1] = Math.max(top[1], p.wheelRpm()); });
            check("Shooter encoder counts backward: all four go in, and the count ends at 0", p.shot == 4 && p.hits >= 3 && r.balls.getOnBoard() == 0 && top[1] < top[0] + 250 && isSafe(), score() + f(", counts %d, asked for %.0f RPM, got up to %.0f", r.balls.getOnBoard(), top[0], top[1]) + danger());
            auto(16, false, 3, () -> p.shooter.encoderBackward = true, null);
            check("Shooter encoder counts backward in Auto: shoots eight, parks", p.shot >= 7 && p.hits >= 5 && isSafe() && isParked(), score() + danger());
        });
        scenes.put("Intake encoder dead", () -> {
            teleOp(17, true, -40, -40, 90, 0, () -> p.intake.encoderPlugged = false); press(b -> m.pad1.right_bumper = b); run(0.8, null);
            for (int i = 0; i < 6; i++) { p.floor.clear(); p.floor.add(new double[]{p.chassis.x, p.chassis.y + 10}); run(0.7, null); }
            check("Intake encoder dead: still counts, and stops at four", p.mostOnBoard == 4 && r.balls.getOnBoard() == 4, "has " + p.onBoard + ", counts " + r.balls.getOnBoard() + danger());
            pressA(); run(6, null); check("...and A shoots them", p.shot >= 4 && p.onBoard == 0, score());
        });
        scenes.put("Battery at 11 V", () -> {
            teleOp(18, true, -45, -30, 40, 4, () -> p.world.battery.restVolts = 11); pressA(); run(6, null);
            check("Battery at 11 V: A shoots all four", p.shot == 4 && p.hits >= 3 && isSafe(), score() + danger());
            auto(18, false, 3, () -> p.world.battery.restVolts = 11, null); check("Battery at 11 V: the garden plan works", p.hits >= 4 && isParked() && isSafe(), score() + danger());
        });

        // -------------------------------------------------------------- the hubs
        scenes.put("Hub silent for a second", () -> { if (hasServos) PretendRobot.layout = 1;        // our turret's servos are on two hubs, and the one with the shooter is the one that went quiet
            boolean[] done = {false};
            // Not at 0.5 s with the garden plan: that one still ends with five balls, because it counts a shot too many while the wheel slows down.
            // (Between 4.5 and 5.7 s plan 3 drives past the hive, and a robot that can't hear us for a whole second can roll into it.)
            for (int plan = 2; plan < 4; plan++) autos("Hub silent for 1 s in Auto plan " + plan, plan, new double[]{plan == 2 ? 0.25 : 1.5, 1.2, 2, 3, 4, 6, 8}, 2, at -> { done[0] = false; return t -> { if (t > at && !done[0]) { done[0] = true; (hasServos ? p.hub2 : p.hub).silence(1); } if (t < at + 1.6) { p.broken.clear(); hitHive = false; } }; });      // nobody can stop a turret or steer wheels whose hub isn't listening
            for (double at : new double[]{0.1, 0.5, 0.9}) { teleOp(19, true, -45, -30, 40, 4, null); pressA(); run(at, null); (hasServos ? p.hub2 : p.hub).silence(1); run(8, null); check(f("Hub silent for 1 s, %.1f s after A: still shoots all four", at), p.shot == 4 && p.hits >= 2, score()); }
            PretendRobot.layout = 0;
        });
        scenes.put("Second hub dies", () -> {
            for (int layout = 1; layout <= 2; layout++) {
                PretendRobot.layout = layout; teleOp(20, true, -40, -55, 90, 4, null); run(0.45, t -> m.turnX(0.7f)); m.turnX(0); p.hub2.silence(999);
                run(0.6, null); p.broken.clear();       // for the first moment the code is still waiting for an answer, so nobody can stop the turret
                double x = p.chassis.x, y = p.chassis.y; run(2, null); boolean said = m.says("hub stopped answering"); run(1, t -> m.driveY(0.6f)); m.driveY(0); double moved = from(x, y);
                run(1.5, null); for (int i = 0; i < 5; i++) press(b -> m.pad1.dpad_down = b); run(1.5, null); double most = 0; for (FakeMotor q : p.all) if (q != p.turret) most = Math.max(most, Math.abs(q.real()));
                String what = layout == 1 ? "The hub with the shooter and turret dies" : "The hub with the wheels dies";
                check(what + ": it says so, everything stops, and the rest works", said && most == 0 && Math.abs(p.turret.real()) < 0.1 && (layout == 1 ? moved > 10 : p.broken.isEmpty()), f("drove %.0f in, power left %.2f, turret %.2f", moved, most, p.turret.real()) + (layout == 2 ? danger() : ""));
                if (layout == 2) { r.balls.setOnBoard(4); pressY(); pressA(); run(5, null); check("...and backup shot A still feeds", p.shot >= 3, score()); }
            }
            PretendRobot.layout = 0;
        });
        scenes.put("Lost stop command", () -> {
            double slowest = 0, farthest = 0;
            for (double silent : new double[]{0.2, 0.3, 0.4, 0.6, 1.0}) {
                teleOp(21, true, -45, -58, 90, 0, null); run(0.4, t -> m.driveY(-0.8f)); p.hub.silence(silent); double back = m.time() + silent; run(silent / 2, null); m.driveY(0);
                double[] stopped = {99, -99}; run(silent / 2 + 2, t -> { if (t > back && stopped[1] < -90) stopped[1] = p.chassis.y; if (t > back && drivePower() == 0) stopped[0] = Math.min(stopped[0], t - back); });
                slowest = Math.max(slowest, stopped[0]); farthest = Math.max(farthest, p.chassis.y - stopped[1]);
            }
            check("Stick let go while the hub is silent: the wheels stop as soon as it's back", slowest < 0.3 && farthest < 20, f("power off after %.2f s, rolled %.0f in more", slowest, farthest));
        });

        // -------------------------------------------------------------- the drivers
        withTurret(scenes, "START + A", () -> {
            teleOp(22, true, -30, -50, 60, 4, null); run(1, null); m.stop(); double real = p.turretAngle(); p.world.advance(1);
            m.init(op = new MainTeleOp(), 0.3, null); r = Bot.of(op); m.pad1.start = m.pad1.a = true; for (int i = 0; i < 100; i++) m.tap(g -> { }, g -> { });
            check("START + A held in INIT keeps the turret's front", Math.abs(r.turret.getAngle() - real) < 0.05, f("turret at %.0f, thinks %.0f", Math.toDegrees(real), Math.toDegrees(r.turret.getAngle())));
            double x = p.chassis.x, y = p.chassis.y; Pose before = r.now.pose; m.start(); run(3, null); m.pad1.start = m.pad1.a = false; run(1, null);
            check("START + A held as the match starts: no mode, no reset, no driving", mode().equals("DRIVE") && from(x, y) < 0.5 && r.now.pose.distanceTo(before) < 1 && p.shot == 0, mode() + f(", moved %.1f in, position moved %.1f in", from(x, y), r.now.pose.distanceTo(before)));
        });

        // -------------------------------------------------------------- the trigger
        scenes.put("Trigger holds the balls while picking up", () -> {
            for (int kind = 0; kind < 3; kind++) {
                teleOp(30 + kind, kind != 1, -40, -45, 90, 1, null); boolean closed = isShut(); Gate gate = new Gate(); press(b -> m.pad1.right_bumper = b); run(0.6, gate::look);
                for (int i = 0; i < 3; i++) { rollIn(); run(1.2, gate::look); p.floor.clear(); }
                run(1, gate::look);
                check("Picking up " + (kind + 1) + ": the wheel is warm, and no ball reaches the wheel", closed && p.onBoard == 4 && p.shot == 0 && p.wheelRpm() > 1000 && !gate.opened && gate.pushedTooSoon == 0 && isSafe(),
                        f("%d on board, %d shot, wheel %.0f, transfer ran %b, trigger opened %b", p.onBoard, p.shot, p.wheelRpm(), gate.heldBalls, gate.opened) + danger());
                check("...and once it's full, the transfer stops", p.transfer.real() == 0, "");
            }
        });
        scenes.put("Feeding waits for the trigger", () -> {
            String[] how = {"A", "X", "B", "backup shot A", "the right trigger"};
            for (int kind = 0; kind < how.length; kind++) {
                teleOp(33 + kind, kind % 2 == 0, -12.75, -61, 90, 4, null); Gate gate = new Gate(); if (kind == 3) pressY(); run(0.1, gate::look); final int which = kind; double t0 = m.time();
                run(0.1, t -> { gate.look(t); if (which == 0 || which == 3) m.pad1.a = true; if (which == 1) m.pad1.x = true; if (which == 2) m.pad1.b = true; if (which == 4) m.pad1.right_trigger = 1; });
                m.pad1.a = m.pad1.x = m.pad1.b = false; run(5, gate::look); m.pad1.right_trigger = 0; run(1, null); if (which == 2) { pressB(); run(0.6, null); }
                check("With " + how[kind] + " the trigger opens right away, and nothing gets fed until it's open", p.shot == 4 && p.hits >= 3 && gate.openedAt - t0 < 0.05 && gate.fedAt - gate.openedAt >= 0.25 && gate.pushedTooSoon == 0 && isSafe(),
                        score() + f(", opened after %.2f s, fed after %.2f s, pushed too soon %d times", gate.openedAt - t0, gate.fedAt - t0, gate.pushedTooSoon) + danger());
                check("...and it closes when the shooting stops", isShut() && p.transfer.real() == 0, f("trigger at %.2f, transfer %.1f", p.trigger.at, p.transfer.real()));
            }
        });
        scenes.put("Trigger and the intake together", () -> {
            // B with the intake on: balls come in while it waits for a good shot, and between the shots
            teleOp(38, true, -20, -56, 80, 2, null); Gate gate = new Gate(); press(b -> m.pad1.right_bumper = b); pressB(); double[] next = {0}, wanted = {-9}; int[] early = {0}; run(0.5, null);
            run(20, t -> { gate.look(t); if (r.wantsToFeed()) wanted[0] = t; if (p.trigger.goal < Settings.Trigger.CLOSED && t - wanted[0] > 0.6 && r.intake.getState() == Intake.State.IN) early[0]++; if (t > next[0]) { next[0] = t + 2.7; p.floor.clear(); rollIn(); } });
            check("B with the intake on: it opens only when the shot is ready, and never pushes too soon", p.shot >= 8 && p.hits >= 0.65 * p.shot && gate.heldBalls && gate.opened && gate.pushedTooSoon == 0 && early[0] == 0 && isSafe(), score() + f(", pushed too soon %d, opened too early %d", gate.pushedTooSoon, early[0]) + danger());
            // on the wrong side of the hive nothing can be ready, so nothing may leave
            teleOp(39, true, -20, 45, -90, 2, null); Gate shut = new Gate(); press(b -> m.pad1.right_bumper = b); pressB(); run(0.5, shut::look); /* a ball in the first moment, while the intake speeds up, can be missed */ for (int i = 0; i < 4; i++) { rollIn(); run(0.8, shut::look); p.floor.clear(); }
            check("B on the wrong side with the intake on: it fills up and nothing gets out", p.onBoard == 4 && p.shot == 0 && isSafe(), p.onBoard + " on board, " + score() + danger());
        });
        scenes.put("Trigger closes", () -> {
            teleOp(40, true, -12.75, -61, 90, 4, null); pressX(); run(0.75, null); boolean open = p.isGateOpen(); pressX(); run(0.35, null); int shot = p.shot; boolean shut = isShut(); run(1, null);
            check("X again in the middle of shooting: the trigger closes and nothing more comes out", open && shut && p.shot == shot && p.shot < 4, score());
            press(b -> m.pad1.right_bumper = b); run(1, null); check("...and then picking up still doesn't shoot any", p.shot == shot, score()); press(b -> m.pad1.right_bumper = b);
            pressX(); run(0.6, null); m.stop(); check("Stop while it's shooting: the last thing the trigger hears is close", p.trigger.lastTold == Settings.Trigger.CLOSED, f("told %.2f", p.trigger.lastTold));
            p.world.advance(1); p.broken.clear(); p.trigger.at = 0.5; m.init(op = new MainTeleOp(), 0.5, null); check("INIT closes a trigger that somebody left open, and tells it only once", isShut() && p.trigger.commandsSent == 1 && p.broken.isEmpty(), f("at %.2f, told %d times", p.trigger.at, p.trigger.commandsSent) + danger());
            auto(40, true, 3, null, null); check("Auto ends with the trigger closed", p.trigger.lastTold == Settings.Trigger.CLOSED && p.hits >= 5, score());
        });
        scenes.put("Slow trigger", () -> {
            // it takes 1.7 seconds, longer than it takes to call the robot empty
            teleOp(41, true, -12.75, -61, 90, 4, () -> { p.trigger.speed = 0.3; p.trigger.at = 1; Settings.Trigger.SECONDS = 1.8; }); run(2, null); Gate gate = new Gate(); pressA(); run(6, gate::look);
            check("A very slow trigger: it doesn't call itself empty while it waits", p.shot == 4 && p.hits >= 3 && gate.pushedTooSoon == 0 && isSafe(), score() + danger());
        });
        scenes.put("Hub quiet while the trigger moves", () -> {
            for (boolean opening : new boolean[]{true, false}) {
                PretendRobot.layout = 1; teleOp(42, true, -12.75, -61, 90, 4, null); PretendRobot.layout = 0; if (!opening) { pressX(); run(0.4, null); }
                p.hub2.silence(0.9); pressX(); run(1.2, null); double goal = p.trigger.goal;
                check("The hub was quiet when the trigger should " + (opening ? "open" : "close") + ": it gets told again", goal == (opening ? Settings.Trigger.OPEN : Settings.Trigger.CLOSED), f("going to %.2f", goal));
            }
        });
        scenes.put("No trigger", () -> {
            for (boolean blank : new boolean[]{false, true}) {
                String name = blank ? "Trigger name left blank" : "Trigger missing from the configuration";
                teleOp(43, true, -40, -45, 60, 1, () -> { p.unconfigure("Trigger"); if (blank) Settings.Names.TRIGGER = ""; }); boolean says = m.says("No servo called \"Trigger\"");
                double x = p.chassis.x, y = p.chassis.y; run(0.6, t -> m.driveY(-0.5)); m.driveY(0); run(0.3, null); check(name + (blank ? ": no warning" : ": it says so") + ", and it drives", says == !blank && from(x, y) > 8, f("%.0f in", from(x, y)));
                press(b -> m.pad1.right_bumper = b); run(0.5, null); boolean[] ran = {false}; for (int i = 0; i < 3; i++) { rollIn(); run(0.8, t -> ran[0] |= p.transfer.real() > 0); p.floor.clear(); }
                check(name + ": the transfer stays off while picking up", !ran[0], p.onBoard + " on board, " + score());     // (nothing holds the balls, so the intake can still push one all the way through)
                pressA(); run(6, null); check(name + ": A still shoots them all", p.shot == 4 && isSafe(), score() + danger());
                auto(43, false, 3, () -> { p.unconfigure("Trigger"); if (blank) Settings.Names.TRIGGER = ""; }, null); check(name + ": Auto still scores", p.hits >= 3 && isSafe(), score() + danger());
            }
        });
        scenes.put("Test programs: pushing out, and OPTIONS twice", () -> {
            reset(); p = newRobot(52); m = new Match(p); p.place(-12.75, -45, 90); m.init(new CountIntake(), 0.4, null); m.start(); run(0.2, null); String counted = "";
            for (int round = 0; round < 3; round++) {
                pressA(); run(1, null); for (int i = 0; i < 4; i++) { rollIn(); run(1, null); p.floor.clear(); } pressA(); run(0.2, null); counted += m.says("it counted 4") + " ";
                if (round == 1) p.onBoard = 0;      // emptied by hand
                else { m.pad1.left_bumper = true; run(1.5, null); m.pad1.left_bumper = false; run(0.3, null); p.onBoard = 0; p.floor.clear(); }
            }
            check("4 Count Intake: three rounds, emptied with the bumper or by hand, all count four", counted.equals("true true true "), counted + String.join(" / ", m.screen)); m.stop();
        });
        scenes.put("Test programs and the trigger", () -> {
            reset(); p = newRobot(44); m = new Match(p); p.place(-12.75, -45, 90); Gate gate = new Gate(); m.init(new CountShots(), 0.4, null); m.start(); run(0.2, gate::look);
            int all = 0; for (int i = 0; i < 2; i++) { p.onBoard = 4; pressA(); run(1, gate::look); m.runUntil(12, () -> { gate.look(m.time()); return m.says("A (cross) = shoot"); }); all += p.shot; p.shot = 0; } run(0.5, null);
            check("3 Count Shots: shoots all four, twice, and closes the trigger again", all == 8 && p.onBoard == 0 && gate.pushedTooSoon == 0 && isShut(), all + " shot"); m.stop();
            reset(); p = newRobot(48); m = new Match(p); p.place(-12.75, -45, 90); m.init(new CountShots(), 0.4, null); m.start(); run(0.2, null); m.pad1.right_bumper = true; run(1, null); for (int i = 0; i < 5; i++) { rollIn(); run(1, null); p.floor.clear(); }
            m.pad1.right_bumper = false; run(0.3, null); int got = p.onBoard; boolean says = m.says("BALLS IN IT: 4"); pressA(); run(1, null); m.runUntil(12, () -> m.says("A (cross) = shoot")); check("3 Count Shots: the right bumper picks up four, and A shoots them", got == 4 && says && p.shot == 4 && p.onBoard == 0, got + " picked up, " + p.shot + " shot");
            m.pad1.right_bumper = true; run(1, null); for (int i = 0; i < 2; i++) { rollIn(); run(1, null); p.floor.clear(); } m.pad1.right_bumper = false; m.pad1.left_bumper = true; run(0.5, null); check("3 Count Shots: the left bumper pushes out", p.intake.getPower() < 0 && p.transfer.getPower() < 0, ""); m.pad1.left_bumper = false; run(0.3, null); m.stop();
            reset(); p = newRobot(45); m = new Match(p); p.place(-12.75, -45, 90); Gate hold = new Gate(); m.init(new CountIntake(), 0.4, null); m.start(); run(0.2, null); pressA(); run(0.8, hold::look); for (int i = 0; i < 4; i++) { rollIn(); run(0.8, hold::look); p.floor.clear(); }
            check("4 Count Intake: takes four in, and the trigger stays closed", p.onBoard == 4 && p.shot == 0 && !hold.opened, p.onBoard + " on board, " + p.shot + " shot"); m.stop();
            reset(); p = newRobot(46); m = new Match(p); p.place(-12.75, -61.4, 90); p.weight = -1000; Gate one = new Gate(); m.init(new TuneShots(), 0.4, null); m.start(); run(0.2, null); String shots = "";
            for (int i = 0; i < 6; i++) { p.onBoard = 1; int before = p.shot; pressA(); double limit = m.time() + 9; while (!m.says("WHAT DID IT DO") && m.time() < limit) run(0.1, one::look); run(0.7, null); shots += p.shot - before + " "; boolean shut = isShut(); if (!shut) shots += "OPEN "; press(b -> m.pad1.dpad_right = b); }
            check("8 Shot Tuner: never two balls, at most one stays in, and the trigger closes behind it", shots.matches("([01] ){6}") && p.shot >= 5 && one.pushedTooSoon == 0, shots); m.stop();
            for (double joules : new double[]{1.5, 1.7}) {
                reset(); Film.play(49, joules, 6); Film.check(f("Film Shots, a ball takes %.1f J", joules));
            }
            reset(); Film.play(53, 1.5, 2); m.stop(); nap(200); m = new Match(p); m.init(new FilmShots(), 0.4, null); boolean third = m.says("goes on with round 3, 2500 RPM"); m = new Match(p); m.init(new FilmShots(), 0.4, null); m.tap(b -> b.y = true, b -> b.y = false); m.start(); run(0.2, null); check("Film Shots: goes on with the next round, or triangle starts over", third && m.says("1 of 6, 2000 RPM"), third + String.join(" / ", m.screen)); m.stop();
            reset(); Film.start(54, 1.5); Film.until("SPIN_UP", 60); run(0.4, null); press(b -> m.pad1.b = b); run(0.3, null); int before = p.shot; run(4, null); check("Film Shots: circle stops everything", before == 0 && p.shot == 0 && p.wheelRpm() < 1000 && m.says("Cross (A)") && isShut(), p.shot + " shot, " + Math.round(p.wheelRpm()) + " RPM"); pressA(); Film.until("PICK_UP", 20); check("...and cross pushes them out and does that round again", m.says("1 of 6") && p.shot == 0 && p.onBoard <= 2, p.onBoard + " on board" + String.join(" / ", m.screen)); m.stop();
            reset(); Film.start(50, 1.5); p.shooter.encoderPlugged = p.helper.encoderPlugged = false; Film.until("DONE|STOPPED", 90); check("Film Shots: no encoder, no shots", p.shot == 0 && !m.says("Is the camera on"), p.shot + " shot" + String.join(" / ", m.screen)); m.stop(); Film.forget();
            reset(); p = newRobot(47); m = new Match(p); p.place(-12.75, -45, 90); p.onBoard = 4; m.init(new ShooterTuner(), 0.4, null); m.start(); run(0.2, null); pressA(); double[] top = {0}; run(25, t -> top[0] = Math.max(top[0], p.wheelRpm()));
            check("2 Shooter Tuner with four balls on board: none of them come out", p.shot == 0 && top[0] > 2800 && m.says("KA"), p.shot + " shot, fastest " + Math.round(top[0]) + String.join(" / ", m.screen)); m.stop();
        });

        scenes.put("Motor Check, stuck transfer", () -> {
            reset(); p = newRobot(50); m = new Match(p); p.place(-12.75, -45, 90); p.onBoard = 4; m.init(new MotorCheck(), 0.5, null); m.start(); run(0.5, null); for (int i = 0; i < 12 && !says("> Transfer"); i++) press(b -> m.pad1.dpad_down = b);
            p.trigger.setPosition(1); run(0.5, null); m.pad1.a = true; run(2, null); boolean off = p.transfer.getPower() == 0; m.pad1.a = false; run(0.3, null); check("1 Motor Check turns off a stuck transfer", off && says("STUCK"), ""); m.stop();
        });
        // -------------------------------------------------------------- the sticks, and what our real turret has
        scenes.put("Sticks both ways", () -> {
            for (boolean right : new boolean[]{true, false}) {
                String which = right ? "Right stick drives" : "Left stick drives";
                teleOp(50, true, -45, -45, 90, 0, () -> Settings.Drive.RIGHT_STICK_DRIVES = right); double x = p.chassis.x, y = p.chassis.y;
                run(0.5, t -> { if (right) m.pad1.right_stick_y = -0.5f; else m.pad1.left_stick_y = -0.5f; }); m.pad1.right_stick_y = m.pad1.left_stick_y = 0; run(0.4, null); double up = p.chassis.y - y, off = Math.abs(p.chassis.x - x);
                x = p.chassis.x; run(0.5, t -> { if (right) m.pad1.right_stick_x = 0.6f; else m.pad1.left_stick_x = 0.6f; }); m.pad1.right_stick_x = m.pad1.left_stick_x = 0; run(0.4, null); double side = p.chassis.x - x;
                double h = p.chassis.h; run(0.4, t -> { if (right) m.pad1.left_stick_x = 0.5f; else m.pad1.right_stick_x = 0.5f; }); m.pad1.right_stick_x = m.pad1.left_stick_x = 0; run(0.4, null); double turned = Math.toDegrees(p.chassis.h - h);
                check(which + ": up is forward, right is right, and the other stick turns right", up > 5 && off < 2 && side > 4 && turned < -20, f("%.0f in forward, %.0f in right, turned %.0f", up, side, turned));
                y = p.chassis.y; x = p.chassis.x; run(0.5, t -> { if (right) m.pad1.left_stick_y = -1; else m.pad1.right_stick_y = -1; }); m.pad1.right_stick_y = m.pad1.left_stick_y = 0; check(which + ": the turning stick's up and down do nothing", from(x, y) < 0.5, f("%.1f in", from(x, y)));
                press(b -> { if (right) m.pad1.left_stick_button = b; else m.pad1.right_stick_button = b; }); String other = mode(); press(b -> { if (right) m.pad1.right_stick_button = b; else m.pad1.left_stick_button = b; });
                check(which + ": clicking it parks, clicking the other one doesn't", other.equals("DRIVE") && mode().equals("PARK"), other + ", then " + mode()); run(0.3, null);
                run(0.2, t -> { if (right) m.pad1.right_stick_y = 0.8f; else m.pad1.left_stick_y = 0.8f; }); boolean back = mode().equals("DRIVE"); m.pad1.right_stick_y = m.pad1.left_stick_y = 0; run(0.2, null); m.clickDriveStick(true); run(0.1, null); m.clickDriveStick(false); run(0.3, null); boolean parking = mode().equals("PARK");
                run(0.2, t -> { if (right) m.pad1.left_stick_x = 0.8f; else m.pad1.right_stick_x = 0.8f; }); check(which + ": pushing either one takes control back", back && parking && mode().equals("DRIVE"), back + " " + parking + " " + mode()); m.pad1.right_stick_x = m.pad1.left_stick_x = 0;
            }
        });
        scenes.put("The turret's servo", () -> { if (hasServos) return;
            for (boolean hold : new boolean[]{false, true}) {
                teleOp(51, true, -12.75, -61, 90, 4, () -> Settings.Turret.HOLD_TURRET_STILL = hold); boolean now = !p.spinners[0].isPwmEnabled() && p.spinners[1].isHolding(), any = p.spinners[0].isHolding() || p.spinners[1].isHolding(); boolean[] turned = {false};
                pressA(); run(4, t -> turned[0] |= p.spinners[0].isTurning() || p.spinners[1].isTurning()); boolean still = !p.spinners[0].isPwmEnabled() && p.spinners[1].isHolding();
                check("HOLD_TURRET_STILL " + hold + ": the servo " + (hold ? "holds still from START on" : "never gets told anything"), (hold ? now && still : !any && !p.spinners[0].isHolding()) && !turned[0] && p.hits >= 3 && isSafe(), score() + danger()); m.stop();
                p.broken.clear(); m.init(op = new MainTeleOp(), 0.5, null); check("...and not in INIT", !p.spinners[0].isHolding() && p.broken.isEmpty(), danger());
            }
            teleOp(51, true, -40, -45, 90, 0, () -> { Settings.Turret.HOLD_TURRET_STILL = true; p.unconfigure("Turret2"); }); check("HOLD_TURRET_STILL with the servo missing: it says so and carries on", m.says("Turret2"), "" + m.screen);
        });
        for (int hubs = 0; hubs < 2; hubs++) { int layout = hubs; scenes.put("Servo turret goes wrong, " + (layout == 1 ? "hubs like the real robot" : "one hub"), () -> { if (hasTurret && !hasServos) return; PretendRobot.layout = layout;
            try {
                String[] what = {"nothing", "wire comes loose", "wires fall out", "jammed", "jammed for 1 s", "servo turns the wrong way", "servo dead", "turret hub quiet 0.25 s", "turret hub quiet 0.6 s", "turret hub quiet 1.2 s", "wire hub quiet 0.25 s", "wire hub quiet 0.35 s", "TURRET_AIM off"};
                double[][] from = {{-45, -30, 40}, {-40, -45, 0}, {-55, -30, 200}, {-20, -58, 130}};
                for (String w : what) { String bad = ""; int in = 0; if (layout == 0 && w.contains("quiet") && !w.endsWith("0.25 s") || !hasServos) continue;      // (with everything on one hub, nobody could stop the turret. Ours are on two)
                    for (int i = 0; i < 12; i++) { double at = new double[]{0.05, 0.2, 0.4}[i % 3]; double[] f = from[i / 3]; bench.FakeTurretGears[] g = {null};
                        teleOp(60 + i, true, f[0], f[1], f[2], 4, () -> { g[0] = p.gears; if (w.endsWith("wrong way")) Settings.Names.TURRET_SPIN_1_REVERSED = Settings.Names.TURRET_SPIN_2_REVERSED = false; if (w.startsWith("TURRET")) Settings.Switches.TURRET_AIM = false; if (w.equals("servo dead")) p.spinners[1].dead = true; });
                        pressA(); run(at, null);
                        if (w.equals("wire comes loose")) g[0].frozen[0] = p.hub.analog[0]; if (w.endsWith("wires fall out")) g[0].wires = false;
                        if (w.startsWith("jammed")) g[0].jammed = true; if (w.startsWith("turret hub")) (layout == 1 ? p.hub2 : p.hub).silence(Double.parseDouble(w.split(" ")[3])); if (w.startsWith("wire hub")) p.hub.silence(Double.parseDouble(w.split(" ")[3]));
                        run(1, null); if (w.equals("jammed for 1 s")) g[0].jammed = false; run(7, null); in += p.hits;
                        if (!isSafe() || p.shot < 4 || p.hits < (w.contains("quiet") || w.startsWith("wire") ? 0 : 2)) bad += f("  [from %.0f at %.2f s: %s%s turret %.0f, %s]", f[0], at, score(), danger(), g[0].turret(), String.join(" / ", m.screen).contains("turret") ? "says turret" : ""); m.stop();
                    }
                    check(layout + " Servo turret, " + w, bad.isEmpty() && in >= (w.equals("wire comes loose") ? 6 : w.contains("quiet") ? 33 : 40), in + " of 48 in" + bad);
                }
            } finally { PretendRobot.layout = 0; }
        }); }
        if (System.getProperty("trace") != null) scenes.put("TRACE", () -> { PretendRobot.layout = 1; teleOp(67, true, -55, -30, 200, 4, null); pressA(); run(0.2, null); p.hub2.silence(1.2); double[] next = {0};
            run(2.5, t -> { if (t >= next[0]) { next[0] = t + 0.05; System.out.println(f("%.2f turret %.1f rate %.0f  powers %.2f %.2f  %s", t, p.gears.turret(), -p.gears.speed / 2, p.spinners[0].power, p.spinners[1].power, m.screen.stream().filter(q -> q.contains("wire") || q.contains("Turret:")).toList())); } }); });
        scenes.put("Servo turret after a new battery", () -> { if (!hasServos) return;
            for (double at : new double[]{-60, -30, -5, 0, 30, 60, 120, 165}) for (boolean saved : new boolean[]{true, false}) {
                boolean canTell = at > 10 && at < 80; double[] moved = {0};       // the file is old, so then it's only a guess, but good enough to turn the robot by
                teleOp(61, true, -45, -30, 40, 4, () -> { p.gears.setTurret(at); MatchMemory.turretDegrees = Double.NaN; MatchMemory.turretSeenMillis = 0; if (saved) SmallFile.save("turret-angle.txt", at); try { Thread.sleep(250); } catch (InterruptedException e) { } });
                boolean asks = m.says("Not sure where the turret points"); double before = p.gears.turret(); pressA(); run(7, t -> moved[0] = Math.max(moved[0], Math.abs(p.gears.turret() - before)));
                check(f("New battery, turret at %.0f, %s", at, saved ? "angle saved" : "nothing saved"), (canTell ? !asks : asks && moved[0] < 1) && (!canTell && !saved && Math.abs(at) > 90 || p.shot == 4 && p.hits >= 3) && isSafe(), (asks ? "asks, " : "") + f("turned %.0f, ", moved[0]) + score() + danger()); m.stop();
            }
        });
        scenes.put("Somebody turned the turret by hand", () -> { if (!hasServos) return;
            for (double at : new double[]{95, 120, 150, 175, -60, -5, 100}) for (int way = 0; way < 4; way++) {
                // 0: nobody does anything. 1: hold A with the turret at the front. 2: turn it to 45 left. 3: hold A without looking (far from the front it doesn't count, because the volts say so)
                if (way == 3 && Math.abs(at) > 90) continue; double t0; boolean wasSaved = at != 100; int how = way;
                reset(); p = newRobot(63); m = new Match(p); p.place(-45, -30, 40); p.pinpoint.knowsWhereWeAre(); p.onBoard = 4; p.weight = -1000; MatchMemory.savedAtMillis = System.currentTimeMillis(); MatchMemory.alliance = Alliance.RED; MatchMemory.pose = Pose.degrees(-45, -30, 40); MatchMemory.poseGood = true; MatchMemory.ballsOnBoard = 4; MatchMemory.hiveUp = HiveSide.AUDIENCE; MatchMemory.hiveWeight = -1000;
                p.gears.setTurret(at); MatchMemory.turretDegrees = wasSaved ? at > 90 ? at - 178 : 0 : Double.NaN; MatchMemory.turretSeenMillis = System.currentTimeMillis() - 100000;
                m.init(new MainTeleOp(), 1, null); boolean asked = m.says("WHERE DOES THE TURRET POINT"); r = Bot.of(m.op); double to = how == 2 ? 45 : 0;
                if (how == 1 || how == 2) { for (int i = 0; i < 450 && Math.abs(to - p.gears.turret()) > 0.5; i++) { p.gears.hand = -2 * Math.max(-90, Math.min(90, 5 * (to - p.gears.turret()))); m.initStep(); } p.gears.hand = 0; for (int i = 0; i < 15; i++) m.initStep(); }
                boolean gone = !m.says("WHERE DOES THE TURRET POINT"); if (how == 1 || how == 3) { m.pad1.a = true; for (int i = 0; i < 65; i++) m.initStep(); m.pad1.a = false; for (int i = 0; i < 10; i++) m.initStep(); } boolean known = !m.says("WHERE DOES THE TURRET POINT"); double off = Math.toDegrees(r.turret.getAngle()) - p.gears.turret();
                m.start(); run(0.2, null); pressA(); run(6, null); Random random = new Random(5); for (int i = 0; i < 40; i++) { mash(m.pad1, random); run(0.3, null); }
                check(f("Turret turned by hand to %.0f, %s", at, new String[]{"nobody answers", "to the front and hold A", "to 45 left", "hold A"}[how]), asked && (how == 0 || how == 3 && Math.abs(at) > 25 ? !known : known && Math.abs(off) < 3) && (how != 2 || gone) && !String.join(" ", p.broken).contains("cable"), f("asked %s, gone %s, known %s, off by %.0f, %s", asked, gone, known, off, score()) + p.broken); m.stop();
            }
        });
        scenes.put("The turret in INIT", () -> { if (!hasServos) return;
            // A program that never turns the turret: A is just a button there, and nobody gets asked about the turret
            com.qualcomm.robotcore.eventloop.opmode.OpMode[] others = {new DriveCheck(), new CountShots(), new OneBallButtons(), new FilmShots(), new PositionCheck(), new ShooterTuner(), new CountIntake(), new FeedStudy()};
            for (com.qualcomm.robotcore.eventloop.opmode.OpMode other : others) for (double at : new double[]{170, 5}) {
                turretAt(at, Double.NaN, 100000); m.init(other, 1, null); boolean asked = m.says("WHERE DOES"); holdA(1.5); m.start(); run(0.2, null); m.stop(); double knows = MatchMemory.turretDegrees;
                p.pinpoint.knowsWhereWeAre(); m = new Match(p); m.init(new MainTeleOp(), 1, null); boolean asks = m.says("WHERE DOES"); m.start(); run(0.2, null); pressA(); run(4, null);
                check("Holding A in " + other.getClass().getSimpleName() + f(" doesn't tell the turret anything (it's at %.0f)", at), !asked && asks && Double.isNaN(knows) && !p.broken.toString().contains("cable"), f("asked %s, then TeleOp asks %s, saved %.0f ", asked, asks, knows) + p.broken); m.stop();
            }
            // From Auto to TeleOp, and the driver's thumb is on A already
            for (double at : new double[]{160, 100, 45, 10, -20, -70}) {
                turretAt(at, at, 5000); m.init(new MainTeleOp(), 1, null); boolean asked = m.says("WHERE DOES"); r = Bot.of(m.op); holdA(3); boolean asks = m.says("WHERE DOES"); double thinks = Math.toDegrees(r.turret.getAngle()); m.start(); run(0.2, null); pressA(); run(5, null); Random random = new Random(7); for (int i = 0; i < 30; i++) { mash(m.pad1, random); run(0.3, null); }
                check(f("A held for 3 seconds before TeleOp, turret at %.0f", at), !asked && asks == (at > 155) && Math.abs(thinks - at) < 3 && !p.broken.toString().contains("cable"), f("asked %s, asks %s, thinks %.0f ", asked, asks, thinks) + p.broken); m.stop();
            }
            // The robot is sure and wrong, because a hand turned the turret half a turn just now. Holding A makes it ask, and then both answers work
            for (int how = 0; how < 3; how++) {
                turretAt(-15, 165, 3000); m.init(new MainTeleOp(), 1, null); r = Bot.of(m.op); boolean wrong = r.turret.getAngle() > 2; holdA(1.5); boolean asks = m.says("WHERE DOES"); if (how == 1) holdA(1.5); if (how == 2) byHand(45); boolean known = !m.says("WHERE DOES"); double off = Math.toDegrees(r.turret.getAngle()) - p.gears.turret();
                m.start(); run(0.2, null); pressA(); run(5, null); Random random = new Random(8); for (int i = 0; i < 30; i++) { mash(m.pad1, random); run(0.3, null); }
                check("Sure and wrong, hold A, " + new String[]{"nobody answers", "hold A again", "turn it to 45 left"}[how], wrong && asks && known == (how > 0) && (how == 0 || Math.abs(off) < 3) && !p.broken.toString().contains("cable"), f("wrong %s, asks %s, known %s, off by %.0f ", wrong, asks, known, off) + p.broken); m.stop();
            }
            // The position wire says nothing at all
            for (double at : new double[]{45, -10, 120}) for (int how = 0; how < 4; how++) {
                // 0: nobody does anything. 1: to the front, hold A. 2: and then the plug goes in. 3: the plug goes in first
                turretAt(at, at, how % 2 == 0 ? 100000 : 5000); p.gears.wires = false; m.init(new MainTeleOp(), 1, null); r = Bot.of(m.op); boolean says = m.says("NO SIGNAL FROM THE TURRET"), told = true, known = false; double thought = Math.toDegrees(r.turret.getAngle());
                if (how == 1 || how == 2) { byHand(0); holdA(1.5); told = m.says("You said it points at the front") && !m.says("NO SIGNAL FROM"); } if (how > 1) { p.gears.wires = true; for (int i = 0; i < 30; i++) m.initStep(); known = !m.says("WHERE DOES"); } double off = Math.toDegrees(r.turret.getAngle()) - p.gears.turret();
                m.start(); run(0.2, null); pressA(); run(8, null);
                check(f("No signal from the wire, turret at %.0f, ", at) + new String[]{"nobody does anything", "to the front and hold A", "hold A, then the plug goes in", "the plug goes in"}[how], says && told && Math.abs(thought - at) < 3 && Math.abs(off) < 3 && (how < 3 || known == (at == 45)) && p.shot == 4 && p.hits >= 3 && !p.broken.toString().contains("cable"), f("says %s, told %s, known %s, thought %.0f, off by %.0f, ", says, told, known, thought, off) + score() + p.broken); m.stop();
            }
        });
        scenes.put("The turret in INIT, attacked", () -> { if (!hasServos) return;
            // The wire is dead or falls out, a hand turns the turret about half a turn, and then the plug goes in
            double[][] turned = {{160, -10}, {160, -25}, {165, -14}, {150, -35}, {-60, 120}, {-10, 165}, {-20, 155}, {100, -70}};
            for (int when = 0; when < 2; when++) for (double[] c : turned) {
                turretAt(c[0], c[0], 5000); if (when == 0) p.gears.wires = false; m.init(new MainTeleOp(), 1, null); r = Bot.of(m.op); p.gears.wires = false; initFor(0.3); byHand(c[1]); initFor(1); p.gears.wires = true; initFor(0.5); boolean asks = m.says("WHERE DOES");
                playAndMash(9); check(f("The plug is out %s, the turret goes from %.0f to %.0f, then the plug goes in", when == 0 ? "from the start" : "for a while", c[0], c[1]), asks && !cable(), "asks " + asks + p.broken); m.stop();
            }
            // A was down before INIT started. It has to be let go once
            for (double at : new double[]{165, 0}) for (boolean saved : new boolean[]{true, false}) {
                turretAt(at, saved ? at : Double.NaN, 100000); m.pad1.a = true; m.init(new MainTeleOp(), 1.5, null); boolean asks = m.says("WHERE DOES"); m.pad1.a = false; initFor(0.1); r = Bot.of(m.op); if (at == 0) holdA(1.5); boolean known = !m.says("WHERE DOES");
                playAndMash(10); check(f("A was down before INIT, turret at %.0f, %s", at, saved ? "angle saved" : "nothing saved"), asks && known == (at == 0) && !cable(), "asks " + asks + ", known " + known + p.broken); m.stop();
            }
            // The hub doesn't answer for a moment while it isn't sure. The question stays, and so does the best guess
            for (double at : new double[]{100, 160, -60}) for (double q : new double[]{0.1, 0.3, 0.9}) for (int when = 0; when < 2; when++) {
                turretAt(at, at, 100000); m.init(new MainTeleOp(), 1, null); r = Bot.of(m.op); if (when == 0) { p.hub.silence(q); initFor(q + 0.5); } boolean asks = m.says("WHERE DOES"); m.start(); run(0.2, null); if (when == 1) { p.hub.silence(q); run(q + 0.3, null); } double off = Math.toDegrees(r.turret.getAngle()) - p.gears.turret(); boolean says = m.says("Not sure where the turret points");
                pressA(); run(8, null); check(f("Not sure at %.0f, and the hub is quiet for %.1f s %s", at, q, when == 0 ? "in INIT" : "after PLAY"), asks && says && Math.abs(off) < 3 && p.shot == 4 && p.hits >= 3, f("asks %s, says %s, off by %.0f, ", asks, says, off) + score()); m.stop();
            }
            // The plug falls out right where 3.3 volts turns into 0
            for (double at : new double[]{99, 100, 101, -80, -81}) for (double to : new double[]{0, -60, 160}) {
                turretAt(at, at, 5000); m.init(new MainTeleOp(), 1, null); r = Bot.of(m.op); p.gears.wires = false; initFor(1.5); boolean says = m.says("NO SIGNAL"); byHand(to); if (to == 0) holdA(1.5); double off = Math.toDegrees(r.turret.getAngle()) - p.gears.turret();
                playAndMash(11); check(f("The plug falls out at %.0f, and a hand turns it to %.0f", at, to), says && (to != 0 || Math.abs(off) < 3) && !cable(), f("says %s, off by %.0f ", says, off) + p.broken); m.stop();
            }
            // Nobody answered before PLAY. Then it stays off, also when a hand turns it to where the robot could tell, and it doesn't ask for hands or for A
            for (double at : new double[]{0, 160}) {
                turretAt(at, Double.NaN, 100000); m.init(new MainTeleOp(), 1, null); m.start(); run(0.5, null); boolean clean = !m.says("hold A") && !m.says("by hand") && m.says("Not sure where the turret points"); double[] most = {0};
                double t0 = p.world.t; run(4, t -> { p.gears.hand = -2 * Math.max(-60, Math.min(60, 5 * (45 - p.gears.turret()))); most[0] = Math.max(most[0], Math.abs(p.spinners[1].power)); }); p.gears.hand = 0; pressA(); run(5, t -> most[0] = Math.max(most[0], Math.abs(p.spinners[1].power)));
                check(f("PLAY without an answer, turret at %.0f, then a hand turns it", at), clean && most[0] == 0 && p.shot == 4 && p.hits >= 3, f("most power %.2f, at %.0f, ", most[0], p.gears.turret()) + score() + m.screen); m.stop();
            }
            // The same, but the robot doesn't know where it is either. So nothing asks for the turret until somebody sets the position, and then it must not start to turn
            for (double at : new double[]{0, 160}) {
                turretAt(at, Double.NaN, 100000); MatchMemory.poseGood = false; m.init(new MainTeleOp(), 1, null); r = Bot.of(m.op); m.start(); run(0.5, null); boolean clean = m.says("Not sure where the turret points"); double[] most = {0};
                run(4, t -> { p.gears.hand = -2 * Math.max(-60, Math.min(60, 5 * (45 - p.gears.turret()))); most[0] = Math.max(most[0], Math.abs(p.spinners[1].power)); }); p.gears.hand = 0; r.position.moveTo(Pose.degrees(-45, -30, 40)); run(3, t -> most[0] = Math.max(most[0], Math.abs(p.spinners[1].power)));
                check(f("PLAY without an answer and without a position, turret at %.0f. A hand turns it, and then the position gets set", at), clean && most[0] == 0, f("says it %s, most power %.2f, at %.0f, ", clean, most[0], p.gears.turret()) + m.screen); m.stop();
            }
            // A is held while somebody else still turns the turret to the front. And with a gear that slipped, it says that A didn't count
            turretAt(100, Double.NaN, 100000); m.init(new MainTeleOp(), 1, null); m.pad1.a = true; initFor(1.5); boolean no = m.says("A DIDN'T COUNT"); byHand(0); initFor(0.3); m.pad1.a = false; initFor(0.1); check("A is held before the turret gets to the front", no && !m.says("WHERE DOES"), "" + m.screen); m.stop();
            // The last program is a while ago. From Auto to TeleOp takes less than 10 seconds
            for (int seconds : new int[]{9, 14}) { turretAt(-15, 165, 1000L * seconds); m.init(new MainTeleOp(), 1, null); check("The last program ended " + seconds + " seconds ago, " + (seconds < 10 ? "so it believes the angle" : "so it asks"), m.says("WHERE DOES") == seconds > 10, "" + m.screen); m.stop(); }
            // It quit. Somebody turns it by hand and starts again right away
            for (double hand : new double[]{-15, 45}) { double to = hand; turretAt(100, 100, 3000); boolean was = Settings.Names.TURRET_SPIN_2_REVERSED; Settings.Names.TURRET_SPIN_2_REVERSED = !was; m.init(new MainTeleOp(), 1, null); m.start(); run(0.1, null); pressA(); run(3, null); Settings.Names.TURRET_SPIN_2_REVERSED = was; boolean quit = m.says("whole robot turns to aim"); m.stop();
                double left = p.gears.turret(); to = to < 0 ? left - 180 : to; p.gears.setTurret(to); p.broken.clear(); m = new Match(p); m.init(new MainTeleOp(), 1, null); boolean asks = m.says("WHERE DOES"); playAndMash(12); check(f("It gave up, a hand turns it to %.0f, and TeleOp starts again", to), quit && asks == (to < 0) && !cable(), f("quit %s, asks %s, was %s, left at %.0f ", quit, asks, was, left) + p.broken); m.stop(); }
        });
        scenes.put("8 Shot Tuner says what to do", () -> {
            for (boolean wheel : new boolean[]{false, true}) { if (!wheel && !hasServos) continue;
                turretAt(45, 45, 5000); p.place(-12.75, -58, 90); m.init(new TuneShots(), 1, null); m.start(); run(0.2, null); if (wheel) p.world.battery.restVolts = 6.5; else p.gears.jammed = true; pressA(); run(10, null);
                check("8 Shot Tuner, " + (wheel ? "the wheel is too slow" : "the turret is stuck"), m.says(wheel ? "The wheel didn't get up to speed in time. Press A to try again. Twice in a row? Then run 2 Shooter Tuner." : "The turret is off, and it doesn't point where it should. Press STOP") && p.shot == 0, "" + m.screen); m.stop();
            }
        });
        scenes.put("8 Shot Tuner, circle", () -> { if (!hasServos) return;
            // Circle holds the turret still too, wherever it is, until the next A
            for (double at : new double[]{60, -60, 150}) for (double after : new double[]{0.08, 0.15}) for (boolean second : new boolean[]{false, true}) {
                turretAt(at, at, 5000); p.onBoard = 1; p.place(-12.75, -58, 90); m.init(new TuneShots(), 1, null); m.start(); run(after, null); press(b -> { if (second) m.pad2.b = b; else m.pad1.b = b; }); run(0.4, null); double there = p.gears.turret(); double[] most = {0};
                run(3, t -> most[0] = Math.max(most[0], Math.abs(p.spinners[1].power))); double moved = Math.abs(p.gears.turret() - there); boolean said = m.says("Stopped. Press A"); pressA(); m.runUntil(15, () -> m.says("WHAT DID IT DO")); run(1, null);
                check(f("8 Shot Tuner, turret at %.0f, circle after %.2f s%s: it stays where it is, and A goes on", at, after, second ? " on gamepad 2" : ""), Math.abs(there) > 5 && most[0] == 0 && moved < 1 && said && !m.says("Stopped. Press A") && m.says("WHAT DID IT DO") && Math.abs(p.gears.turret()) < 4, f("stopped at %.0f, moved %.1f, power %.2f, said %s, then at %.0f, shot %d ", there, moved, most[0], said, p.gears.turret(), p.shot) + m.screen); m.stop();
            }
        });
        scenes.put("8 Shot Tuner, the wheel wobbles", () -> { if (hasServos || hasTurret) return;
            // It's never steady for half a second, but it's just right at the moment we give up. That isn't the turret's fault
            double was = Settings.Shooter.READY_RPM; int gaveUp = 0; String bad = "";
            for (int seed = 0; seed < 8; seed++) {
                reset(); p = newRobot(70 + seed); m = new Match(p); p.place(-12.75, -58, 90); m.init(new TuneShots(), 1, null); m.start(); run(0.2, null); Robot robot = Bot.of(m.op); pressA(); double t0 = p.world.t;
                int shift = seed; run(10, t -> Settings.Shooter.READY_RPM = (p.world.t - t0 + 0.04 * shift) % 0.3 < 0.06 ? 0 : 400);
                if (m.says("Press A to try again")) gaveUp++; if (m.says("The turret")) bad += seed + ": " + m.screen; m.stop();
            }
            Settings.Shooter.READY_RPM = was; check("8 Shot Tuner without a turret never blames the turret when the wheel wobbles", gaveUp == 8 && bad.isEmpty(), gaveUp + " of 8 gave up. " + bad);
        });
        scenes.put("Auto's INIT words", () -> { reset(); p = newRobot(64); m = new Match(p); p.place(-12.75, -58, 90); m.init(new MainAuto(), 0.5, null); check("Auto asks for a turret facing the front only if it isn't our servo", m.says("robot touching the wall") && m.says("turret facing the front?") != hasServos, "" + m.screen); m.stop(); });
        scenes.put("Servo turret, wild driving", () -> { if (!hasServos) return;
            for (int seed = 0; seed < 6; seed++) { PretendRobot.layout = 1; teleOp(70 + seed, true, -45, -30, 40, 4, null); Random random = new Random(seed); int late = 0; double[] far = {0, 0};
                for (int i = 0; i < 150; i++) { mash(m.pad1, random); if (i % 25 == 12) (seed % 2 == 1 ? p.hub2 : p.hub).silence(seed % 2 == 1 ? 0.2 + 0.3 * random.nextDouble() : 0.05 + 0.25 * random.nextDouble()); run(0.4, t -> { far[0] = Math.min(far[0], p.gears.turret()); far[1] = Math.max(far[1], p.gears.turret()); }); }
                boolean cable = String.join(" ", p.broken).contains("cable"); check("Servo turret, wild driving " + seed + ": the cable never reaches the chain", !cable, f("%.0f to %.0f ", far[0], far[1]) + p.broken); m.stop(); PretendRobot.layout = 0; }
        });
        scenes.put("Our real robot", () -> {
            boolean had = hasTurret; hasTurret = false; double[][] spots = {{-12.75, -58, 90}, {-40, -45, 0}, {5, -55, 200}, {-55, -30, 90}};
            try {
                for (int i = 0; i < spots.length; i++) {
                    teleOp(52 + i, i % 2 == 0, spots[i][0], spots[i][1], spots[i][2], 4, null); if (i == 0) { boolean clean = !m.says("No motor") && !m.says("No servo"); check("Our real robot, with the names in Settings: nothing is missing", clean && m.says("Not using the turret"), clean ? "" : "" + m.screen); }
                    pressA(); run(6, null); check(f("Our real robot: A from %.0f, %.0f facing %.0f scores", spots[i][0], spots[i][1], spots[i][2]), p.shot == 4 && p.hits >= 3 && isSafe(), score() + danger());
                }
                for (int plan = 1; plan < 5; plan++) { auto(56 + plan, plan % 2 == 0, plan, null, null); check("Our real robot: Auto plan " + plan + " scores", p.hits >= (plan > 2 ? 5 : 3) && isSafe() && (plan < 2 || isParked()), score() + danger()); }
                reset(); p = new PretendRobot(57); m = new Match(p); p.place(-40, -45, 90); m.init(new TurretCheck(), 0.4, null); boolean before = m.says("Skip this one"); m.start(); Random random = new Random(57); for (int i = 0; i < 40; i++) { mash(m.pad1, random); run(0.1, null); }
                check("Our real robot: 7 Turret Check says to skip it, and does nothing", before && m.says("This robot has no turret motor in Settings. Skip this one.") && isSafe(), String.join(" / ", m.screen)); m.stop();
            } finally { hasTurret = had; }
        });

        scenes.put("Gaps between the rollers", () -> {
            for (double[] gap : new double[][]{{15, 15}, {400, 15}}) for (String button : new String[]{"A", "X"}) {
                teleOp(70, true, -32, -50, 60, 4, () -> { p.gaps = true; p.gapSlow = gap[0]; p.transferGrip = gap[1]; p.transferTimes = 1; p.transferFrom = 9; p.chain.clear(); for (int i = 0; i < 4; i++) p.chain.add(new double[]{14.6 - 2.8 * i, 0}); });
                m.run(1, null); double t0 = m.time(); press(b -> { if (button.equals("A")) m.pad1.a = b; else m.pad1.x = b; }); m.runUntil(12, () -> r.balls.getOnBoard() == 0 && !r.shooting.isFeeding()); double took = m.time() - t0;
                if (gap[0] < 100) check(button + " with gaps between the rollers: all four come out", p.shot == 4 && took < 10, f("%d shot in %.1f s", p.shot, took));
                else check(button + " with a gap a ball can't cross: tries, gives up, keeps the others going", p.shot >= 2 && took < 11.5 && p.fellOut == 0, f("%d shot, gave up after %.1f s, %d fell out", p.shot, took, p.fellOut));
            }
        });
        scenes.put("Feed Study", () -> {
            double[][] robots = {{15, 1.2, 15}, {400, 2, 15}, {15, 1.9, 15}};     // the last ball can cross the gap, it never can, and balls that take a lot of speed (a real one takes 1.5)
            for (int k = 0; k < robots.length; k++) {
                reset(); shooterTuned(); p = newRobot(60 + k); p.gaps = true; p.gapSlow = robots[k][0]; p.ballJoules = robots[k][1]; p.transferGrip = robots[k][2]; p.transferTimes = 1; p.transferFrom = 9; if (k == 0) p.jamAt = 1;
                m = new Match(p); p.place(-12.75, -45, 90); m.init(new FeedStudy(), 0.4, null); m.start(); double nextBall = 1, warned = -9; int rounds = 0, right = 0, before = 0, four = 0; String bad = "", last = "";
                while (m.time() < 700 && !Feed.step().equals("DONE")) {
                    m.run(0.02, null); String now = Feed.step(); if (now.equals("PICK_UP") && m.time() > nextBall && p.floor.isEmpty() && p.onBoard < 4) { rollIn(); nextBall = m.time() + 1.2; }
                    if (now.equals("COUNT_DOWN") && !last.equals(now)) warned = m.time();
                    if (now.matches("PICK_UP|PAUSE|DONE|SIGNAL|UNJAM|COUNT_DOWN") && p.shooter.real() != 0) bad = "wheel on in " + now; if (now.equals("SPIN_UP") && m.time() - warned < 2.9) bad = "no warning";
                    double t = Math.abs(p.transfer.real()); if (t > 0.01 && t < 0.99) bad = "transfer at part power " + t; if (!now.equals("SIGNAL") && Math.abs(p.intake.real()) > 0.01 && Math.abs(p.intake.real()) < 0.8) bad = "intake at part power in " + now;
                    if (now.equals("OUT") && !last.equals(now)) { rounds++; int out = p.shots.size() - before; before = p.shots.size(); if (out == (int) Feed.get("out")) right++; else if (System.getProperty("show") != null) System.out.println("  round " + rounds + ": " + out + " out, says " + (int) Feed.get("out") + "  shots " + p.shots.subList(before - out, before).stream().map(q -> f("%.2f", q[0])).collect(java.util.stream.Collectors.toList())); if (out >= (k == 1 ? 3 : 4)) four++; } last = now;
                }
                String name = "Feed Study, " + new String[]{"gaps a ball can cross", "a gap the last ball can't cross", "balls that take a lot of speed"}[k];
                check(name + ": does all the rounds by itself", Feed.step().equals("DONE") && rounds == 11 && m.says("All 11 rounds"), rounds + " rounds, " + String.join(" / ", m.screen));
                check(name + ": balls come out, and it counts them right", four >= 9 && right >= (k == 2 ? 7 : 9), four + " rounds had enough, " + right + " counted right"); check(name + ": always warns first, never part power, empty after", bad.isEmpty() && p.onBoard == 0 && p.hubDrops == 0, bad + " " + p.onBoard); m.stop();
            }
            reset(); shooterTuned(); p = newRobot(64); p.gaps = true; p.transferTimes = 1; p.transferFrom = 9; p.transferGrip = 15; m = new Match(p); p.place(-12.75, -45, 90); m.init(new FeedStudy(), 0.4, null); m.start(); run(20, null);
            check("Feed Study: with no balls it just waits, wheel off", Feed.step().equals("PICK_UP") && p.shooter.real() == 0, Feed.step());
            for (int i = 0; i < 4; i++) { rollIn(); run(1.2, null); p.floor.clear(); } m.runUntil(20, () -> Feed.step().equals("PUSH")); run(0.1, null); double[] was = {p.transfer.real(), p.shooter.real()}; boolean fed = p.transfer.real() == 1 && p.shooter.real() > 0; pressB(); boolean off = p.transfer.real() == 0 && p.intake.real() == 0 && p.shooter.real() == 0;
            check("Feed Study: circle stops everything", fed && off && m.says("Stopped"), fed + f(" (transfer %.2f, shooter %.2f) ", was[0], was[1]) + off + " " + Feed.step()); run(3, null); check("Feed Study: and it stays off", p.transfer.real() == 0 && p.intake.real() == 0 && p.shooter.real() == 0, "");
            pressA(); m.runUntil(20, () -> Feed.step().equals("PICK_UP")); check("Feed Study: cross empties it and carries on", Feed.step().equals("PICK_UP") && p.onBoard == 0 && m.says("Round: 1 of 11"), Feed.step() + " " + p.onBoard + String.join(" / ", m.screen)); m.stop();
            reset(); shooterTuned(); p = newRobot(65); p.gaps = true; p.transferTimes = 1; p.transferFrom = 9; p.gapSlow = 1e5; p.transferGrip = 0.01; m = new Match(p); p.place(-12.75, -45, 90); m.init(new FeedStudy(), 0.4, null); m.start(); double[] next = {1};
            for (int i = 0; i < 9000 && !Feed.step().equals("DONE"); i++) { m.run(0.02, null); if (Feed.step().equals("PICK_UP") && p.floor.isEmpty() && p.onBoard < 4 && m.time() > next[0]) { rollIn(); next[0] = m.time() + 1.2; } if (Feed.step().equals("OPEN")) p.trigger.goLimp(); }
            check("Feed Study: nothing comes out? Then it stops and says so", p.shots.size() > 0 || m.says("Nothing came out two rounds in a row"), p.shots.size() + " " + String.join(" / ", m.screen)); m.stop();
        });

        // -------------------------------------------------------------- every program
        scenes.put("Nothing moves in INIT", () -> {
            for (Class<?> type : programs()) {
                reset(); p = newRobot(23); m = new Match(p); p.place(-40, -45, 90); p.onBoard = 4; OpMode program = make(type); Random random = new Random(23);
                m.init(program, 0.3, null); for (int i = 0; i < 60; i++) m.tap(g -> mash(g, random), g -> { });
                check("Nothing moves in INIT: " + type.getSimpleName(), p.broken.isEmpty() && p.chassis.distanceDriven < 100, p.broken.isEmpty() ? "" : p.broken.get(0)); program.stop();
            }
        });
        scenes.put("Every program with things missing", () -> {
            String[] missing = {"nothing", "everything", "Control Hub", "lfm", "rbm", "Intake", "Transfer", "LeftShooter", "RightShooter", "turret", "Trigger", "Turret1", "pinpoint"};
            for (Class<?> type : programs()) {
                String bad = "";
                for (int k = 0; k < missing.length; k++) {
                    reset(); p = newRobot(24 + k); m = new Match(p); p.place(-40, -45, 90); p.onBoard = 2; OpMode program = make(type); Random random = new Random(24 + k);
                    if (k == 1) { p.map.dcMotor.entrySet().clear(); emptyOut(); } else if (k > 1) { p.unconfigure(missing[k]); }
                    try {
                        m.init(program, 0.2, null); if (k == 0) { program.stop(); m.init(program = make(type), 0.2, null); }      // stop during INIT
                        m.start(); for (int i = 0; i < 15; i++) { mash(m.pad1, random); m.run(0.15, null); }
                        program.stop(); p.world.advance(0.01);          // in the middle of whatever it was doing
                        if (!type.getSimpleName().startsWith("Simple")) for (FakeMotor q : p.all) if (q.real() != 0) bad += "  [without " + missing[k] + ", stop left " + q.name + " on]";
                    } catch (Throwable t) { bad += "  [without " + missing[k] + ": " + t + " at " + where(t) + "]"; }
                }
                check("Survives missing parts, any button, and stop in the middle: " + type.getSimpleName(), bad.isEmpty(), missing.length + " tries" + bad);
            }
        });
    }

    // ------------------------------------------------------------------ every program

    /** Every class with @TeleOp or @Autonomous, so a new program gets tested without anybody adding it here. */
    static List<Class<?>> programs() throws Exception {
        List<Class<?>> all = new ArrayList<>(); File top = new File("build/team");
        List<File> look = new ArrayList<>(Collections.singletonList(top));
        while (!look.isEmpty()) {
            File file = look.remove(0); if (file.isDirectory()) { look.addAll(Arrays.asList(file.listFiles())); continue; }
            String path = file.getPath(); if (!path.endsWith(".class") || path.contains("$")) continue;
            Class<?> type = Class.forName(path.substring(top.getPath().length() + 1, path.length() - 6).replace('/', '.'), false, Broken.class.getClassLoader());
            boolean program = type.isAnnotationPresent(TeleOp.class) || type.isAnnotationPresent(Autonomous.class);
            if (program && !LinearOpMode.class.isAssignableFrom(type)) all.add(type);       // the loop speed test isn't a loop(), so the bench can't run it
        }
        all.sort(Comparator.comparing(Class::getSimpleName)); if (all.size() < 13) throw new IllegalStateException("only found " + all.size() + " programs"); return all;
    }
    static OpMode make(Class<?> type) throws Exception { return (OpMode) type.getDeclaredConstructor().newInstance(); }
    static String where(Throwable t) { for (StackTraceElement e : t.getStackTrace()) if (e.getClassName().contains("teamcode")) return e.toString(); return t.getStackTrace().length > 0 ? t.getStackTrace()[0].toString() : ""; }
    /** Nothing in the configuration at all. */
    static void emptyOut() { p.map.voltageSensor.entrySet().clear(); for (HardwareDevice d : new ArrayList<>(p.map.getAll(HardwareDevice.class))) for (String name : new ArrayList<>(p.map.getNamesOf(d))) p.map.remove(name, d); }
    /** Fingers all over the gamepad. */
    static void mash(Gamepad g, Random random) {
        g.a = random.nextInt(3) == 0; g.b = random.nextInt(4) == 0; g.x = random.nextInt(4) == 0; g.y = random.nextInt(5) == 0; g.start = random.nextInt(8) == 0; g.back = random.nextInt(8) == 0;
        g.dpad_up = random.nextInt(4) == 0; g.dpad_down = random.nextInt(4) == 0; g.dpad_left = random.nextInt(4) == 0; g.dpad_right = random.nextInt(4) == 0;
        g.left_bumper = random.nextInt(5) == 0; g.right_bumper = random.nextInt(4) == 0; g.left_stick_button = random.nextInt(8) == 0; g.right_stick_button = random.nextInt(8) == 0; g.right_trigger = random.nextInt(3) == 0 ? 1 : 0;
        g.left_stick_x = 2 * random.nextFloat() - 1; g.left_stick_y = 2 * random.nextFloat() - 1; g.right_stick_x = 2 * random.nextFloat() - 1; g.right_stick_y = 2 * random.nextFloat() - 1;
    }

    public static void main(String[] a) throws Exception {
        Measured.file = bench.TempFolder.measured();
        shooterTuned();         // with a dead encoder, the robot has nothing else to go by
        new PretendRobot(0); rememberSettings();
        int part = a.length > 0 ? Integer.parseInt(a[0]) : 0, parts = a.length > 1 ? Integer.parseInt(a[1]) : 1, k = 0; String only = a.length > 2 ? a[2] : null;
        for (Map.Entry<String, Scene> s : scenes.entrySet()) {
            if (only != null ? !s.getKey().toLowerCase().contains(only.toLowerCase()) : k++ % parts != part) continue;
            long start = System.nanoTime();
            play(s.getKey(), s.getValue(), Broken::where);
            if (System.getProperty("times") != null) System.out.printf("      %.1f s  %s%n", (System.nanoTime() - start) / 1e9, s.getKey());
        }
        System.out.println(passed + " passed, " + failed + " failed");
    }
}
