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
        nameTheTurret(); MatchMemory.forget(); hitHive = tookFive = false; topSpeed = 0;
    }

    /** TeleOp with the robot sitting here, for red (blue is turned around). breakIt happens before INIT. */
    static void teleOp(long seed, boolean red, double x, double y, double degrees, int balls, Runnable breakIt) {
        reset(); if (!red) { x = -x; y = -y; degrees += 180; }
        p = new PretendRobot(seed); m = new Match(p); p.setAlliance(red); p.place(x, y, degrees); p.pinpoint.knowsWhereWeAre(); p.onBoard = balls; p.weight = -1000;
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
    /** Watches the trigger and the transfer while something else happens. */
    static final class Gate {
        /** The transfer pushed while the trigger was partly open. Nothing should ever do that. */ int pushedTooSoon;
        /** The transfer ran while the trigger was closed. That's picking up. */ boolean heldBalls;
        boolean opened; double openedAt = -1, fedAt = -1;
        void look(double t) {
            boolean open = p.trigger.at < 0.51, closed = p.trigger.at > 0.99, pushing = p.transfer.real() > 0;
            if (pushing && !open && !closed) pushedTooSoon++;
            if (pushing && closed) heldBalls = true;
            if (p.trigger.goal == 0.5 && openedAt < 0) openedAt = t;
            if (pushing && open && fedAt < 0) fedAt = t;
            opened |= p.isGateOpen();
        }
    }
    /** Puts a ball right in front of the intake. */
    static boolean says(String text) { return m.says(text); }
    static void rollIn() { p.floor.add(new double[]{p.chassis.x + 10 * Math.cos(p.chassis.h), p.chassis.y + 10 * Math.sin(p.chassis.h)}); }
    static boolean isShut() { return p.trigger.at > 0.99 && p.trigger.lastTold == 1; }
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
                teleOp(16, true, -20, -61, 90, 4, null); double t0 = m.time(); pressX(); run(10, t -> { if (t >= t0 + at && Double.isNaN(p.shooter.stuckAt)) { p.shooter.wireFallsOut(); p.helper.wireFallsOut(); } });
                check(f("Shooter encoder dies %.1f s after X: all four come out, and the count ends at 0", at), p.shot == 4 && r.balls.getOnBoard() == 0 && isSafe(), score() + ", counts " + r.balls.getOnBoard() + danger());
            }
            auto(16, false, 3, () -> p.shooter.encoderPlugged = p.helper.encoderPlugged = false, null);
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
            for (int plan = 2; plan < 4; plan++) autos("Hub silent for 1 s in Auto plan " + plan, plan, new double[]{plan == 2 ? 0.5 : 1.5, 1.2, 2, 3, 4, 5, 8}, 2, at -> { done[0] = false; return t -> { if (t > at && !done[0]) { done[0] = true; p.hub.silence(1); } if (t < at + 1.6) { p.broken.clear(); hitHive = false; } }; });      // nobody can stop a turret or steer wheels whose hub isn't listening
            for (double at : new double[]{0.1, 0.5, 0.9}) { teleOp(19, true, -45, -30, 40, 4, null); pressA(); run(at, null); p.hub.silence(1); run(8, null); check(f("Hub silent for 1 s, %.1f s after A: still shoots all four", at), p.shot == 4 && p.hits >= 2, score()); }
        });
        scenes.put("Second hub dies", () -> {
            for (int layout = 1; layout <= 2; layout++) {
                PretendRobot.layout = layout; teleOp(20, true, -40, -55, 90, 4, null); run(0.45, t -> m.turnX(0.7f)); m.turnX(0); p.hub2.silence(999);
                run(0.6, null); p.broken.clear();       // for the first moment the code is still waiting for an answer, so nobody can stop the turret
                double x = p.chassis.x, y = p.chassis.y; run(2, null); boolean said = m.says("hub stopped answering"); run(1, t -> m.driveY(0.6f)); m.driveY(0); double moved = from(x, y);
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
            run(20, t -> { gate.look(t); if (r.wantsToFeed()) wanted[0] = t; if (p.trigger.goal < 1 && t - wanted[0] > 0.6 && r.intake.getState() == Intake.State.IN) early[0]++; if (t > next[0]) { next[0] = t + 2.7; p.floor.clear(); rollIn(); } });
            check("B with the intake on: it opens only when the shot is ready, and never pushes too soon", p.shot >= 8 && p.hits >= 0.75 * p.shot && gate.heldBalls && gate.opened && gate.pushedTooSoon == 0 && early[0] == 0 && isSafe(), score() + f(", pushed too soon %d, opened too early %d", gate.pushedTooSoon, early[0]) + danger());
            // on the wrong side of the hive nothing can be ready, so nothing may leave
            teleOp(39, true, -20, 45, -90, 2, null); Gate shut = new Gate(); press(b -> m.pad1.right_bumper = b); pressB(); run(0.5, shut::look); /* a ball in the first moment, while the intake speeds up, can be missed */ for (int i = 0; i < 4; i++) { rollIn(); run(0.8, shut::look); p.floor.clear(); }
            check("B on the wrong side with the intake on: it fills up and nothing gets out", p.onBoard == 4 && p.shot == 0 && isSafe(), p.onBoard + " on board, " + score() + danger());
        });
        scenes.put("Trigger closes", () -> {
            teleOp(40, true, -12.75, -61, 90, 4, null); pressX(); run(0.75, null); boolean open = p.isGateOpen(); pressX(); run(0.35, null); int shot = p.shot; boolean shut = isShut(); run(1, null);
            check("X again in the middle of shooting: the trigger closes and nothing more comes out", open && shut && p.shot == shot && p.shot < 4, score());
            press(b -> m.pad1.right_bumper = b); run(1, null); check("...and then picking up still doesn't shoot any", p.shot == shot, score()); press(b -> m.pad1.right_bumper = b);
            pressX(); run(0.6, null); m.stop(); check("Stop while it's shooting: the last thing the trigger hears is close", p.trigger.lastTold == 1, f("told %.2f", p.trigger.lastTold));
            p.world.advance(1); p.broken.clear(); p.trigger.at = 0.5; m.init(op = new MainTeleOp(), 0.5, null); check("INIT closes a trigger that somebody left open, and tells it only once", isShut() && p.trigger.commandsSent == 1 && p.broken.isEmpty(), f("at %.2f, told %d times", p.trigger.at, p.trigger.commandsSent) + danger());
            auto(40, true, 3, null, null); check("Auto ends with the trigger closed", p.trigger.lastTold == 1 && p.hits >= 6, score());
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
                check("The hub was quiet when the trigger should " + (opening ? "open" : "close") + ": it gets told again", goal == (opening ? 0.5 : 1), f("going to %.2f", goal));
            }
        });
        scenes.put("No trigger", () -> {
            for (boolean blank : new boolean[]{false, true}) {
                String name = blank ? "Trigger name left blank" : "Trigger missing from the configuration";
                teleOp(43, true, -40, -45, 60, 1, () -> { p.unconfigure("Trigger"); if (blank) Settings.Names.TRIGGER = ""; }); boolean says = m.says("No servo called \"Trigger\"");
                double x = p.chassis.x, y = p.chassis.y; run(0.6, t -> m.driveY(-0.5)); m.driveY(0); run(0.3, null); check(name + (blank ? ": no warning" : ": it says so") + ", and it drives", says == !blank && from(x, y) > 8, f("%.0f in", from(x, y)));
                press(b -> m.pad1.right_bumper = b); run(0.5, null); boolean[] ran = {false}; for (int i = 0; i < 3; i++) { rollIn(); run(0.8, t -> ran[0] |= p.transfer.real() > 0); p.floor.clear(); }
                check(name + ": the transfer stays off while picking up, so no ball reaches the wheel", p.onBoard == 4 && p.shot == 0 && !ran[0], p.onBoard + " on board, " + score());
                pressA(); run(6, null); check(name + ": A still shoots them all", p.shot == 4 && p.hits >= 3 && isSafe(), score() + danger());
                auto(43, false, 3, () -> { p.unconfigure("Trigger"); if (blank) Settings.Names.TRIGGER = ""; }, null); check(name + ": Auto still scores", p.hits >= 6 && isSafe(), score() + danger());
            }
        });
        scenes.put("Test programs and the trigger", () -> {
            reset(); p = new PretendRobot(44); m = new Match(p); p.place(-12.75, -45, 90); Gate gate = new Gate(); m.init(new CountShots(), 0.4, null); m.start(); run(0.2, gate::look);
            int all = 0; for (int i = 0; i < 2; i++) { p.onBoard = 4; pressA(); run(1, gate::look); m.runUntil(12, () -> { gate.look(m.time()); return m.says("A (cross) = shoot"); }); all += p.shot; p.shot = 0; } run(0.5, null);
            check("3 Count Shots: shoots all four, twice, and closes the trigger again", all == 8 && p.onBoard == 0 && gate.pushedTooSoon == 0 && isShut(), all + " shot"); m.stop();
            reset(); p = new PretendRobot(48); m = new Match(p); p.place(-12.75, -45, 90); m.init(new CountShots(), 0.4, null); m.start(); run(0.2, null); m.pad1.right_bumper = true; run(1, null); for (int i = 0; i < 5; i++) { rollIn(); run(1, null); p.floor.clear(); }
            m.pad1.right_bumper = false; run(0.3, null); int got = p.onBoard; boolean says = m.says("BALLS IN IT: 4"); pressA(); run(1, null); m.runUntil(12, () -> m.says("A (cross) = shoot")); check("3 Count Shots: the right bumper picks up four, and A shoots them", got == 4 && says && p.shot == 4 && p.onBoard == 0, got + " picked up, " + p.shot + " shot");
            m.pad1.right_bumper = true; run(1, null); for (int i = 0; i < 2; i++) { rollIn(); run(1, null); p.floor.clear(); } m.pad1.right_bumper = false; m.pad1.left_bumper = true; run(0.5, null); check("3 Count Shots: the left bumper pushes out", p.intake.getPower() < 0 && p.transfer.getPower() < 0, ""); m.pad1.left_bumper = false; run(0.3, null); m.stop();
            reset(); p = new PretendRobot(45); m = new Match(p); p.place(-12.75, -45, 90); Gate hold = new Gate(); m.init(new CountIntake(), 0.4, null); m.start(); run(0.2, null); pressA(); run(0.8, hold::look); for (int i = 0; i < 4; i++) { rollIn(); run(0.8, hold::look); p.floor.clear(); }
            check("4 Count Intake: takes four in, and the trigger stays closed", p.onBoard == 4 && p.shot == 0 && !hold.opened, p.onBoard + " on board, " + p.shot + " shot"); m.stop();
            reset(); p = new PretendRobot(46); m = new Match(p); p.place(-12.75, -61.4, 90); p.weight = -1000; Gate one = new Gate(); m.init(new TuneShots(), 0.4, null); m.start(); run(0.2, null); String shots = "";
            for (int i = 0; i < 6; i++) { p.onBoard = 1; int before = p.shot; pressA(); double limit = m.time() + 9; while (!m.says("WHAT DID IT DO") && m.time() < limit) run(0.1, one::look); run(0.7, null); shots += p.shot - before + " "; boolean shut = isShut(); if (!shut) shots += "OPEN "; press(b -> m.pad1.dpad_right = b); }
            check("8 Shot Tuner: one ball every time, and the trigger closes behind it", shots.equals("1 1 1 1 1 1 ") && one.pushedTooSoon == 0, shots); m.stop();
            for (double joules : new double[]{2, 3}) {
                reset(); shooterTuned(); ShooterStudy.forget(); p = new PretendRobot(49); p.ballJoules = joules; m = new Match(p); p.place(-12.75, -45, 90); m.init(new ShooterStudy(), 0.4, null); m.start(); run(0.2, null); String ones = ""; Study.fastest = 0;
                for (int i = 0; i < 4; i++) { if (p.onBoard == 0) Study.load(4); Study.shoot(); ones += Study.outs + " "; run(0.4, null); }
                pressX(); run(0.3, null); check("Shooter Study: X sets the top speed one step lower", m.says("top speed is 2500"), ""); Study.fastest = 0; int all4 = 0;
                for (int i = 0; i < 16; i++) { Study.load(4); Study.shoot(); run(0.4, null); if (Study.outs == 4 && isShut()) all4++; }
                check(f("Shooter Study: 16 rounds of four, a ball takes %.1f J", joules), ones.replace("1 ", "").length() <= 2 && all4 >= 15 && m.says("ROUNDS DONE"), "part 1: " + ones + ", " + all4 + " rounds with four"); check("Shooter Study: never faster than the top speed", Study.fastest < 2515, f("%.0f RPM", Study.fastest)); m.stop();
            }
            reset(); ShooterStudy.forget(); p = new PretendRobot(50); m = new Match(p); p.place(-12.75, -45, 90); m.init(new ShooterStudy(), 0.4, null); m.start(); run(0.2, null); p.shooter.encoderPlugged = p.helper.encoderPlugged = false; p.onBoard = 4; pressA(); run(4, null); check("Shooter Study: no encoder, no shots", p.shot == 0 && m.says("encoder isn't moving"), p.shot + " shot"); m.stop(); ShooterStudy.forget();
            reset(); p = new PretendRobot(47); m = new Match(p); p.place(-12.75, -45, 90); p.onBoard = 4; m.init(new ShooterTuner(), 0.4, null); m.start(); run(0.2, null); pressA(); run(20, null);
            check("2 Shooter Tuner with four balls on board: none of them come out", p.shot == 0 && p.wheelRpm() > 500, p.shot + " shot, wheel " + Math.round(p.wheelRpm())); m.stop();
        });

        scenes.put("Motor Check, stuck transfer", () -> {
            reset(); p = new PretendRobot(50); m = new Match(p); p.place(-12.75, -45, 90); p.onBoard = 4; m.init(new MotorCheck(), 0.5, null); m.start(); run(0.5, null); for (int i = 0; i < 12 && !says("> Transfer"); i++) press(b -> m.pad1.dpad_down = b);
            p.trigger.setPosition(1); run(0.5, null); m.pad1.a = true; run(2, null); boolean off = p.transfer.getPower() == 0; m.pad1.a = false; run(0.3, null); check("1 Motor Check turns off a stuck transfer", off && says("STUCK"), ""); m.stop();
        });
        // What a person does: turn it by hand, then follow NEXT. s1 and s2 say what's wrong with each servo: "" is fine, "spot" goes to one spot, "dead" doesn't turn, "back" turns the other way
        for (String what : new String[]{"fine", "spot", "spot near", "one dead", "stiff", "second fights", "no wires", "one wire", "by hand later"}) scenes.put("Turret Servo Check, " + what, () -> {
            reset(); p = new PretendRobot(49); m = new Match(p); p.place(-12.75, -45, 90); bench.FakeSpinningServo one = p.spinners[0], two = p.spinners[1]; bench.FakeTurretGears g = p.gears; String n = "Turret Servo Check, " + what + ": ";
            if (what.startsWith("spot")) { one.oneSpot = two.oneSpot = true; g.spot = what.endsWith("near") ? 0 : 90; } if (what.equals("one dead")) one.dead = true; if (what.equals("stiff")) g.sticky = 0.33;
            if (what.equals("second fights")) two.setDirection(com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE); if (what.equals("no wires")) g.wires = false; if (what.equals("one wire")) g.secondWire = false;
            boolean later = what.equals("by hand later"), blind = what.equals("no wires"), spot = what.startsWith("spot"); int[] on = {0, 0};
            Runnable hand = () -> { g.hand = -180; run(1, null); g.hand = 0; run(0.3, null); g.hand = 180; run(1, null); g.hand = 0; run(0.6, null); };
            m.init(new TurretServoCheck(), 0.5, null); check(n + "nothing gets a signal in INIT", !one.isPwmEnabled() && !two.isPwmEnabled(), "");
            if (!later) for (int leg = 0; leg < 4; leg++) { g.hand = leg == 0 ? -180 : leg == 2 ? 180 : 0; for (int i = 0; i < 100; i++) m.initStep(); }
            m.start(); run(0.3, t -> { if (one.isPwmEnabled() || two.isPwmEnabled()) on[0]++; }); check(n + "nothing gets a signal by itself", on[0] == 0, "");
            if (later) { check(n + "asks for the turn by hand", m.says("NEXT: turn the turret a quarter turn"), ""); hand.run(); }
            check(n + (blind ? "sees that there's no wire" : "knows where the turret is"), blind ? m.says("No position wire has moved") : m.says("The turret is") && m.says("Control Hub analog 0") && m.says("the only one") == what.equals("one wire"), String.join(" / ", m.screen));
            double before = g.turret(); double[] far = {0}; m.pad1.a = true; run(8, t -> { if (two.isPwmEnabled()) on[1]++; far[0] = Math.max(far[0], Math.abs(g.turret() - before)); }); m.pad1.a = false; run(0.3, null);
            check(n + "the test stops by itself, never goes far, and the other servo stays limp", !one.isPwmEnabled() && on[1] == 0 && (blind ? far[0] > 3 && far[0] < 25 : what.equals("one dead") ? far[0] < 0.1 && m.says("did NOT move") : far[0] > 3 && far[0] < 50), f("at most %.0f degrees, ", far[0]) + String.join(" / ", m.screen));
            if (!blind) check(n + "it knows if the servo spins", what.equals("one dead") || m.says("GOES TO ONE SPOT") == spot && m.says("SPINS") != spot, String.join(" / ", m.screen));
            else { m.pad1.a = true; run(0.5, null); m.pad1.a = false; run(0.1, null); check(n + "without a wire every push is a bit harder", m.says("That was 0.20 power"), String.join(" / ", m.screen)); press(b -> m.pad1.right_bumper = b); check(n + "the bumper says which way", m.says("Turret1: moves at 0.20, A goes RIGHT"), String.join(" / ", m.screen)); }
            press(b -> m.pad1.dpad_right = b); m.pad1.a = true; run(8, null); m.pad1.a = false; run(0.3, null); if (!blind) check(n + "the same for the second servo", spot ? m.says("Turret2: moves") && !m.says("SPINS") : m.says("Turret2: moves") && m.says("SPINS"), String.join(" / ", m.screen));
            press(b -> m.pad1.dpad_right = b); on[0] = 0; m.pad1.a = true; run(8, t -> { if (one.isPwmEnabled() && two.isPwmEnabled()) on[0]++; }); m.pad1.a = false; run(0.3, null);
            if (spot) check(n + "BOTH stays off", on[0] == 0 && m.says("goes to one spot"), String.join(" / ", m.screen));
            else if (!blind) {
                check(n + "BOTH moves it", on[0] > 0 && m.says("BOTH: moves at"), String.join(" / ", m.screen)); press(b -> m.pad1.x = b); press(b -> m.pad1.x = b); far[0] = 0; m.pad1.a = true; run(25, t -> far[0] = Math.max(far[0], Math.abs(g.turret()))); m.pad1.a = false; run(0.3, null);
                check(n + "SWEEP finishes near the front and stays far from the end of the cable", m.says("SWEEP is done") && m.says("Speed, degrees per second") && far[0] > 44 && far[0] < 72 && Math.abs(g.turret()) < 12 && !one.isPwmEnabled() && !two.isPwmEnabled(), f("went %.0f, ", far[0]) + String.join(" / ", m.screen));
                m.pad1.a = true; run(1.2, null); m.pad1.a = false; run(0.02, null); boolean off = !one.isPwmEnabled() && !two.isPwmEnabled(); check(n + "let go in the middle of a SWEEP, and it stops", off && m.says("You let go"), "");
                press(b -> m.pad1.x = b); press(b -> m.pad1.x = b); g.farLeft = g.farRight = 0; for (int i = 0; i < 12; i++) { m.pad1.b = true; run(0.7, null); m.pad1.b = false; run(0.2, null); } for (int i = 0; i < 25; i++) { m.pad1.a = true; run(0.7, null); m.pad1.a = false; run(0.2, null); }
                check(n + "many nudges never reach the end of the cable", g.farRight < -60 && g.farRight > -90 && g.farLeft > 145 && g.farLeft < 180 && m.says("end of the cable"), f("%.0f to %.0f", g.farRight, g.farLeft));
                m.pad1.b = true; run(0.1, null); g.wires = false; run(0.3, null); check(n + "the wire comes out, and it stops", !one.isPwmEnabled() && !two.isPwmEnabled() && m.says("loose"), String.join(" / ", m.screen)); m.pad1.b = false;
            }
            m.stop(); check(n + "limp after STOP", !one.isPwmEnabled() && !two.isPwmEnabled(), "");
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
        scenes.put("The turret's two servos", () -> {
            for (boolean hold : new boolean[]{false, true}) {
                teleOp(51, true, -12.75, -61, 90, 4, () -> Settings.Turret.HOLD_TURRET_STILL = hold); boolean now = p.spinners[0].isHolding() && p.spinners[1].isHolding(), any = p.spinners[0].isHolding() || p.spinners[1].isHolding(); boolean[] turned = {false};
                pressA(); run(4, t -> turned[0] |= p.spinners[0].isTurning() || p.spinners[1].isTurning()); boolean still = p.spinners[0].isHolding() && p.spinners[1].isHolding();
                check("HOLD_TURRET_STILL " + hold + ": the two servos " + (hold ? "hold still from START on" : "never get told anything"), (hold ? now && still : !any && !p.spinners[0].isHolding()) && !turned[0] && p.hits >= 3 && isSafe(), score() + danger()); m.stop();
                p.broken.clear(); m.init(op = new MainTeleOp(), 0.5, null); check("...and not in INIT", !p.spinners[0].isHolding() && p.broken.isEmpty(), danger());
            }
            teleOp(51, true, -40, -45, 90, 0, () -> { Settings.Turret.HOLD_TURRET_STILL = true; p.unconfigure("Turret1"); }); check("HOLD_TURRET_STILL with a servo missing: it says so and carries on", m.says("Turret1") && p.spinners[1].isHolding(), "");
        });
        scenes.put("Our real robot", () -> {
            boolean had = hasTurret; hasTurret = false; double[][] spots = {{-12.75, -58, 90}, {-40, -45, 0}, {5, -55, 200}, {-55, -30, 90}};
            try {
                for (int i = 0; i < spots.length; i++) {
                    teleOp(52 + i, i % 2 == 0, spots[i][0], spots[i][1], spots[i][2], 4, null); if (i == 0) { boolean clean = !m.says("No motor") && !m.says("No servo"); check("Our real robot, with the names in Settings: nothing is missing", clean && m.says("Not using a turret"), clean ? "" : "" + m.screen); }
                    pressA(); run(6, null); check(f("Our real robot: A from %.0f, %.0f facing %.0f scores", spots[i][0], spots[i][1], spots[i][2]), p.shot == 4 && p.hits >= 3 && isSafe(), score() + danger());
                }
                for (int plan = 1; plan < 5; plan++) { auto(56 + plan, plan % 2 == 0, plan, null, null); check("Our real robot: Auto plan " + plan + " scores", p.hits >= (plan > 2 ? 6 : 3) && isSafe() && (plan < 2 || isParked()), score() + danger()); }
                reset(); p = new PretendRobot(57); m = new Match(p); p.place(-40, -45, 90); m.init(new TurretCheck(), 0.4, null); boolean before = m.says("Skip this one"); m.start(); Random random = new Random(57); for (int i = 0; i < 40; i++) { mash(m.pad1, random); run(0.1, null); }
                check("Our real robot: 7 Turret Check says to skip it, and does nothing", before && m.says("This robot has no turret motor in Settings. Skip this one.") && isSafe(), String.join(" / ", m.screen)); m.stop();
            } finally { hasTurret = had; }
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
            String[] missing = {"nothing", "everything", "Control Hub", "lfm", "rbm", "Intake", "Transfer", "LeftShooter", "RightShooter", "turret", "Trigger", "Turret1", "pinpoint"};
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
        g.left_bumper = random.nextInt(5) == 0; g.right_bumper = random.nextInt(4) == 0; g.left_stick_button = random.nextInt(8) == 0; g.right_stick_button = random.nextInt(8) == 0; g.right_trigger = random.nextInt(3) == 0 ? 1 : 0;
        g.left_stick_x = 2 * random.nextFloat() - 1; g.left_stick_y = 2 * random.nextFloat() - 1; g.right_stick_x = 2 * random.nextFloat() - 1; g.right_stick_y = 2 * random.nextFloat() - 1;
    }

    public static void main(String[] a) throws Exception {
        Measured.file = File.createTempFile("measured", ".txt"); Measured.file.delete();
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
