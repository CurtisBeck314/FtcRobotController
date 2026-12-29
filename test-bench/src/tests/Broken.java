package tests;
import bench.*;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.aim.AimSettings;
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
 * still score, or at least stay safe. Prints PASS or FAIL for each, like Tele. "./java.sh tests.Broken 0 1 turret" runs only
 * the scenes with "turret" in their name.
 */
public final class Broken {
    interface Scene { void run() throws Exception; }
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
        MatchMemory.forget(); hitHive = tookFive = false; topSpeed = 0;
    }

    /** TeleOp with the robot sitting here, for red (blue is turned around). breakIt happens before INIT. */
    static void teleOp(long seed, boolean red, double x, double y, double degrees, int balls, Runnable breakIt) {
        reset(); if (!red) { x = -x; y = -y; degrees += 180; }
        p = new PretendRobot(seed); m = new Match(p); p.setAlliance(red); p.place(x, y, degrees); p.onBoard = balls; p.weight = -1000;
        MatchMemory.savedAtMillis = System.currentTimeMillis(); MatchMemory.alliance = red ? Alliance.RED : Alliance.BLUE; MatchMemory.pose = Pose.degrees(x, y, degrees); MatchMemory.poseGood = true;
        MatchMemory.ballsOnBoard = balls; MatchMemory.hiveUp = red ? HiveSide.AUDIENCE : HiveSide.REAR; MatchMemory.hiveWeight = -1000;
        if (breakIt != null) breakIt.run();
        begin(new MainTeleOp());
    }
    /** A whole autonomous. breakIt happens before INIT, during happens every loop. */
    static void auto(long seed, boolean red, int plan, Runnable breakIt, DoubleConsumer during) {
        reset(); double[] at = Settings.Auto.START_FIRST; double side = red ? 1 : -1;
        p = new PretendRobot(seed); m = new Match(p); p.setAlliance(red); p.place(side * at[0], side * at[1], at[2] + (red ? 0 : 180)); p.onBoard = 4; Try.garden(p, red);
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
            if (!isSafe() || !isInZone() || p.hits < needIn) bad += f("  [at %.1f s: %s%s]", times[i], score(), danger());
        }
        check(what, bad.isEmpty(), f("%d of %d parked off the wall, at least %d in", parked, times.length, fewest) + bad);
    }
    static void pressA() { press(b -> m.pad1.a = b); }
    static void pressB() { press(b -> m.pad1.b = b); }
    static void pressX() { press(b -> m.pad1.x = b); }
    static void pressY() { press(b -> m.pad1.y = b); }
    static void clickPark() { press(b -> m.pad1.left_stick_button = b); }
    static void fault(boolean on) { p.pinpoint.fault = on ? DeviceStatus.FAULT_NO_PODS_DETECTED : null; }

    static {
        // -------------------------------------------------------------- the turret
        scenes.put("Turret encoder wire falls out", () -> {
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
        scenes.put("Restart Robot between the programs", () -> {
            teleOp(3, true, -30, -58, 90, 4, null); run(1, t -> m.pad1.right_stick_x = 0.4f); m.pad1.right_stick_x = 0; run(0.5, null); m.stop(); double angle = p.turretAngle();
            for (FakeMotor q : p.all) q.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);        // the hub starts counting at 0 again
            p.world.advance(3); p.broken.clear(); m.init(op = new MainTeleOp(), 0.5, null); r = Bot.of(op);
            check("Restart Robot with the turret turned: it remembers the angle, and INIT says to check it", Math.abs(r.turret.getAngle() - angle) < 0.03 && m.says("robot restarted"), f("turret at %.0f, thinks %.0f", Math.toDegrees(angle), Math.toDegrees(r.turret.getAngle())));
            m.start(); run(2, t -> m.pad1.right_stick_x = -0.4f); run(2, t -> m.pad1.right_stick_x = 0.4f); m.pad1.right_stick_x = 0; run(0.3, null); pressX(); run(5, null);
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
            run(1, t -> m.pad1.left_stick_y = 0.6f); m.pad1.left_stick_y = 0; check("...and the sticks still drive", from(x, y) > 10, f("%.0f in", from(x, y)));
        });
        scenes.put("Pinpoint off for a second", () -> {
            for (int plan = 2; plan < 4; plan++) autos("Pinpoint off for 1 s in Auto plan " + plan, plan, new double[]{0.3, 1.5, 3, 4, 5, 7, 9}, 2, at -> t -> fault(t > at && t < at + 1));
            for (int kind = 0; kind < 3; kind++) {
                teleOp(6, true, kind == 1 ? -25 : -45, kind == 1 ? -60 : -30, 40, 4, null); double t0 = m.time(); if (kind == 0) pressA(); else if (kind == 1) pressX(); else clickPark();
                run(7, t -> fault(t > t0 + 0.4 && t < t0 + 1.4));
                check("Pinpoint off for 1 s in TeleOp, during " + new String[]{"A: shoots all four", "X: shoots all four", "park: still parks"}[kind], (kind == 2 ? isParked() : p.shot == 4 && p.hits >= 3) && isSafe(), score() + danger());
            }
        });
        scenes.put("Pinpoint jumps", () -> {
            boolean[] done = {false};
            autos("Pinpoint's power blinks in Auto", 2, new double[]{0.5, 1.5, 3, 3.6, 4.2, 5}, 3, at -> { done[0] = false; return t -> { if (t > at && !done[0]) { done[0] = true; p.pinpoint.powerBlink(0.4); } }; });
            autos("Pinpoint says 0, 0, 0 in Auto", 3, new double[]{0.5, 3, 4, 6, 8, 10}, 3, at -> { done[0] = false; return t -> { if (t > at && !done[0]) { done[0] = true; p.pinpoint.setTo(0, 0, 0); } }; });
            autos("Pinpoint jumps 40 in in Auto", 2, new double[]{0.5, 1.5, 3, 4, 5}, 3, at -> { done[0] = false; return t -> { if (t > at && !done[0]) { done[0] = true; p.pinpoint.jump(-30, 26, 0.5); } }; });
            for (int kind = 0; kind < 3; kind++) {
                teleOp(7, false, kind == 1 ? -25 : -45, kind == 1 ? -60 : -30, 40, 4, null); if (kind == 0) pressA(); else if (kind == 1) pressX(); else clickPark();
                run(0.4, null); p.pinpoint.powerBlink(0.4); run(7, null); double off = Math.hypot(r.now.pose.x - p.chassis.x, r.now.pose.y - p.chassis.y);
                check("Pinpoint's power blinks during " + new String[]{"A: shoots all four", "X: shoots all four", "park: stays safe"}[kind], (kind == 2 ? off < 16 || !r.now.poseGood : p.shot == 4 && p.hits >= 2 && r.now.poseGood) && isSafe(), score() + f(", position off by %.1f in", off) + danger());
            }
        });
        scenes.put("Pod counting backward", () -> {
            for (int kind = 0; kind < 3; kind++) {          // nobody has run Position Check yet, so CHECKED is false
                final int which = kind; Runnable breakIt = () -> { Settings.Position.CHECKED = false; if (which == 0) p.pinpoint.forwardBackward = true; if (which == 1) p.pinpoint.sidewaysBackward = true; if (which == 2) p.pinpoint.podsSwapped = true; };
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
                teleOp(10 + i, red, spots[i][0], spots[i][1], spots[i][2], 4, null); if (i == 2) p.audienceUp = !red;
                r.position.moveTo(Pose.degrees(40, 30, 200)); m.run(0.3, null); double x = p.chassis.x, y = p.chassis.y;
                pressY(); if (i == 0) pressA(); else if (i == 1) pressB(); else pressX();
                run(5, null); check((red ? "Red" : "Blue") + " backup shot " + "ABX".charAt(i) + " with a wrong position", p.shot == 4 && p.hits >= 3 && from(x, y) < 1.5 && isSafe(), score() + danger());
            }
        });
        scenes.put("Rolled by hand between Auto and TeleOp", () -> {
            for (boolean red : new boolean[]{true, false}) {
                auto(12, red, 2, null, null); double x = p.chassis.x, y = p.chassis.y, h = p.chassis.h; p.broken.clear();
                for (int i = 1; i <= 100; i++) { p.chassis.x = x + (red ? 0.3 : -0.3) * i; p.chassis.y = y + 0.1 * i; p.chassis.h = h + 0.02 * i; p.world.advance(0.03); }
                begin(new MainTeleOp()); run(0.3, null); double off = Math.hypot(r.now.pose.x - p.chassis.x, r.now.pose.y - p.chassis.y);
                check((red ? "Red" : "Blue") + ", rolled 32 in by hand between Auto and TeleOp: still knows where it is", r.now.poseGood && off < 2, f("off by %.1f in", off));
            }
        });

        // -------------------------------------------------------------- driving
        scenes.put("One drive motor missing", () -> {
            for (String name : new String[]{"lfm", "lbm", "rfm", "rbm"}) {
                Runnable breakIt = () -> { for (FakeMotor q : p.all) if (q.name.equals(name)) q.powerPlugged = false; };
                teleOp(13, true, -45, -45, 60, 4, breakIt); double x = p.chassis.x, y = p.chassis.y; run(1, t -> m.pad1.left_stick_y = 0.7f); m.pad1.left_stick_y = 0; double moved = from(x, y);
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
                    p = new PretendRobot(14); p.place(x, y, degrees); p.world.advance(0.001);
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
                teleOp(16, true, -20, -61, 90, 4, null); double t0 = m.time(); pressX(); run(10, t -> { if (t >= t0 + at && Double.isNaN(p.shooter.stuckAt)) p.shooter.wireFallsOut(); });
                check(f("Shooter encoder dies %.1f s after X: all four come out, and the count ends at 0", at), p.shot == 4 && r.balls.getOnBoard() == 0 && isSafe(), score() + ", counts " + r.balls.getOnBoard() + danger());
            }
            auto(16, false, 3, () -> p.shooter.encoderPlugged = false, null);
            check("Shooter encoder dead in Auto: shoots, never holds five, parks", p.shot >= 4 && p.hits >= 2 && isSafe() && isParked(), score() + danger());
        });
        scenes.put("Shooter encoder counts backward", () -> {
            teleOp(16, true, -20, -61, 90, 4, () -> p.shooter.encoderBackward = true); pressX(); double[] top = {0, 0}; run(8, t -> { top[0] = Math.max(top[0], r.shooter.getWheel().getTarget()); top[1] = Math.max(top[1], p.wheelRpm()); });
            check("Shooter encoder counts backward: all four go in, and the count ends at 0", p.shot == 4 && p.hits >= 3 && r.balls.getOnBoard() == 0 && top[1] < top[0] + 250 && isSafe(), score() + f(", counts %d, asked for %.0f RPM, got up to %.0f", r.balls.getOnBoard(), top[0], top[1]) + danger());
            auto(16, false, 3, () -> p.shooter.encoderBackward = true, null);
            check("Shooter encoder counts backward in Auto: shoots eight, parks", p.shot >= 7 && p.hits >= 6 && isSafe() && isParked(), score() + danger());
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
            auto(18, false, 3, () -> p.world.battery.restVolts = 11, null); check("Battery at 11 V: the garden plan works", p.hits >= 6 && isParked() && isSafe(), score() + danger());
        });

        // -------------------------------------------------------------- the hubs
        scenes.put("Hub silent for a second", () -> {
            boolean[] done = {false};
            // Not at 0.5 s with the garden plan: that one still ends with five balls, because it counts a shot too many while the wheel slows down.
            for (int plan = 2; plan < 4; plan++) autos("Hub silent for 1 s in Auto plan " + plan, plan, new double[]{plan == 2 ? 0.5 : 1.5, 1.2, 2, 3, 4, 5, 8}, 2, at -> { done[0] = false; return t -> { if (t > at && !done[0]) { done[0] = true; p.hub.silence(1); } if (t < at + 1.2) p.broken.clear(); }; });      // nobody can stop a turret whose hub isn't listening
            for (double at : new double[]{0.1, 0.5, 0.9}) { teleOp(19, true, -45, -30, 40, 4, null); pressA(); run(at, null); p.hub.silence(1); run(8, null); check(f("Hub silent for 1 s, %.1f s after A: still shoots all four", at), p.shot == 4 && p.hits >= 2, score()); }
        });
        scenes.put("Second hub dies", () -> {
            for (int layout = 1; layout <= 2; layout++) {
                PretendRobot.layout = layout; teleOp(20, true, -40, -55, 90, 4, null); run(0.45, t -> m.pad1.right_stick_x = 0.7f); m.pad1.right_stick_x = 0; p.hub2.silence(999);
                run(0.6, null); p.broken.clear();       // for the first moment the code is still waiting for an answer, so nobody can stop the turret
                double x = p.chassis.x, y = p.chassis.y; run(2, null); boolean said = m.says("hub stopped answering"); run(1, t -> m.pad1.left_stick_y = 0.6f); m.pad1.left_stick_y = 0; double moved = from(x, y);
                run(1.5, null); for (int i = 0; i < 5; i++) press(b -> m.pad1.dpad_down = b); run(1.5, null); double most = 0; for (FakeMotor q : p.all) if (q != p.turret) most = Math.max(most, Math.abs(q.real()));
                String what = layout == 1 ? "The hub with the shooter and turret dies" : "The hub with the wheels dies";
                check(what + ": it says so, everything stops, and the rest works", said && most == 0 && Math.abs(p.turret.real()) < 0.1 && (layout == 1 ? moved > 10 : p.broken.isEmpty()), f("drove %.0f in, power left %.2f, turret %.2f", moved, most, p.turret.real()) + (layout == 2 ? danger() : ""));
                if (layout == 2) { r.balls.setOnBoard(4); pressY(); pressA(); run(5, null); check("...and backup shot A still feeds", p.shot == 4, score()); }
            }
            PretendRobot.layout = 0;
        });
        scenes.put("Lost stop command", () -> {
            double slowest = 0, farthest = 0;
            for (double silent : new double[]{0.2, 0.3, 0.4, 0.6, 1.0}) {
                teleOp(21, true, -45, -58, 90, 0, null); run(0.4, t -> m.pad1.left_stick_y = -0.8f); p.hub.silence(silent); double back = m.time() + silent; run(silent / 2, null); m.pad1.left_stick_y = 0;
                double[] stopped = {99, -99}; run(silent / 2 + 2, t -> { if (t > back && stopped[1] < -90) stopped[1] = p.chassis.y; if (t > back && drivePower() == 0) stopped[0] = Math.min(stopped[0], t - back); });
                slowest = Math.max(slowest, stopped[0]); farthest = Math.max(farthest, p.chassis.y - stopped[1]);
            }
            check("Stick let go while the hub is silent: the wheels stop as soon as it's back", slowest < 0.3 && farthest < 20, f("power off after %.2f s, rolled %.0f in more", slowest, farthest));
        });

        // -------------------------------------------------------------- the drivers
        scenes.put("START + A", () -> {
            teleOp(22, true, -30, -50, 60, 4, null); run(1, null); m.stop(); double real = p.turretAngle(); p.world.advance(1);
            m.init(op = new MainTeleOp(), 0.3, null); r = Bot.of(op); m.pad1.start = m.pad1.a = true; for (int i = 0; i < 100; i++) m.tap(g -> { }, g -> { });
            check("START + A held in INIT keeps the turret's front", Math.abs(r.turret.getAngle() - real) < 0.05, f("turret at %.0f, thinks %.0f", Math.toDegrees(real), Math.toDegrees(r.turret.getAngle())));
            double x = p.chassis.x, y = p.chassis.y; Pose before = r.now.pose; m.start(); run(3, null); m.pad1.start = m.pad1.a = false; run(1, null);
            check("START + A held as the match starts: no mode, no reset, no driving", mode().equals("DRIVE") && from(x, y) < 0.5 && r.now.pose.distanceTo(before) < 1 && p.shot == 0, mode() + f(", moved %.1f in, position moved %.1f in", from(x, y), r.now.pose.distanceTo(before)));
        });

        // -------------------------------------------------------------- every program
        scenes.put("Nothing moves in INIT", () -> {
            for (Class<?> type : programs()) {
                reset(); p = new PretendRobot(23); m = new Match(p); p.place(-40, -45, 90); p.onBoard = 4; OpMode program = make(type); Random random = new Random(23);
                m.init(program, 0.3, null); for (int i = 0; i < 60; i++) m.tap(g -> mash(g, random), g -> { });
                check("Nothing moves in INIT: " + type.getSimpleName(), p.broken.isEmpty() && p.chassis.distanceDriven < 100, p.broken.isEmpty() ? "" : p.broken.get(0)); program.stop();
            }
        });
        scenes.put("Every program with things missing", () -> {
            String[] missing = {"nothing", "everything", "Control Hub", "lfm", "rbm", "intake", "transfer", "sr", "sl", "turret", "pinpoint"};
            for (Class<?> type : programs()) {
                String bad = "";
                for (int k = 0; k < missing.length; k++) {
                    reset(); p = new PretendRobot(24 + k); m = new Match(p); p.place(-40, -45, 90); p.onBoard = 2; OpMode program = make(type); Random random = new Random(24 + k);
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
        g.left_bumper = random.nextInt(5) == 0; g.right_bumper = random.nextInt(4) == 0; g.left_stick_button = random.nextInt(8) == 0; g.right_trigger = random.nextInt(3) == 0 ? 1 : 0;
        g.left_stick_x = 2 * random.nextFloat() - 1; g.left_stick_y = 2 * random.nextFloat() - 1; g.right_stick_x = 2 * random.nextFloat() - 1;
    }

    public static void main(String[] a) throws Exception {
        Measured.file = File.createTempFile("measured", ".txt"); Measured.file.delete();
        // What "2 Shooter Tuner" finds on the pretend robot. With a dead encoder, the robot has nothing else to go by.
        Settings.Shooter.KS = FakeMotor.COASTS ? 0.422 : 0.618; Settings.Shooter.KV = FakeMotor.COASTS ? 0.002027 : 0.001956; Settings.Shooter.KA = FakeMotor.COASTS ? 0.002237 : 0.00204;
        new PretendRobot(0); rememberSettings();
        int part = a.length > 0 ? Integer.parseInt(a[0]) : 0, parts = a.length > 1 ? Integer.parseInt(a[1]) : 1, k = 0; String only = a.length > 2 ? a[2] : null;
        for (Map.Entry<String, Scene> s : scenes.entrySet()) {
            if (only != null ? !s.getKey().toLowerCase().contains(only.toLowerCase()) : k++ % parts != part) continue;
            long start = System.nanoTime();
            try { s.getValue().run(); } catch (Throwable t) { check(s.getKey(), false, t + " at " + where(t)); }
            if (System.getProperty("times") != null) System.out.printf("      %.1f s  %s%n", (System.nanoTime() - start) / 1e9, s.getKey());
        }
        System.out.println(passed + " passed, " + failed + " failed");
    }
}
