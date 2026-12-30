package bench;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.teamcode.aim.*;
import org.firstinspires.ftc.teamcode.shared.*;
import java.util.*;

/**
 * The whole pretend robot on a pretend BIOBUZZ field: drivetrain, intake, transfer, trigger, flywheel, turret,
 * Pinpoint, yellow balls on the floor, and a hive that tips. It does NOT know what the robot code is
 * thinking. It only sees motor powers and servo positions, like a real robot, so it can catch the code being wrong.
 *
 * It's built like our real robot, so there's no turret motor. The turret faces the front and the whole robot turns. A test
 * that wants a turret with a motor sets Settings.Names.TURRET_MOTOR = "turret" before it makes one of these.
 */
public final class PretendRobot implements World.Thing {
    public final World world = new World();
    public final FakeHub hub = new FakeHub(world), hub2 = new FakeHub(world); public static int layout = 0; public final List<FakeMotor> all = new ArrayList<>();
    public final Chassis chassis = new Chassis();
    public final HardwareMap map = new HardwareMap(null, null);
    public final GoBildaPinpointDriver pinpoint;
    /** The intake can only take the next ball this long after the last one. The closest two on the real robot were 0.47 s apart. */ public double apart = Double.parseDouble(System.getProperty("apart", "0.35"));
    public boolean partPowerSilencesHub = true; public int hubDrops = 0; private double quietAgain = -1;
    public boolean transferStalls = true; private double atTrigger = Double.NaN;
    public final FakeMotor lf, lb, rf, rb, intake, transfer, shooter, helper, turret;
    /** The gate in front of the wheel, and the two servos that turn the turret on the real robot. */
    public final FakeServo trigger; public final FakeSpinningServo[] spinners = new FakeSpinningServo[2]; public final FakeTurretGears gears;
    public final FakeMotor.Spin wheel, turretSpin, intakeSpin, transferSpin;
    private final Random random;

    /** Java's Random gives nearly the same first numbers for seeds 1, 2, 3. This mixes them up first. */
    public static Random random(long seed) { return new Random((seed + 1) * 0x9E3779B97F4A7C15L); }

    // ---- how this pretend robot is built
    public double ballJoules = REAL_FEED ? 1.5 : 1.2;             // energy a ball takes from the wheel at 3000 RPM (a guess)
    public double feedFirstSeconds = 0.22, feedGapSeconds = 0.20;   // at full transfer power
    public double turretLimit = Math.toRadians(100); public double turretGear = 5.592, turretLimitRight = Double.NaN, exitHeight = 15, exitForward = 4;
    /** Balls get past the trigger while it's further open than this. 1 is closed and 0.5 is open. */ public double gapStarts = 0.75;
    /** False if nobody ever built a trigger. Then nothing holds the balls back. */ public boolean hasTrigger = true;
    /** How hard and how long a ball holds the intake back. */ public double ballNm = 0.044, ballSeconds = 0.30; /** Like the real robot on Dec 29, 2026: each ball adds 0.45 to 0.75 amps for 0.3 s, three rub 2.4 amps more, four rub 4.8 more, and five get stuck. */ public double threeNm = 0.176, fullNm = 0.352, fiveNm = 0.7, shakeNm = 0.003; private double shake; private final List<double[]> drags = new ArrayList<>(); private final Random ballDice = new Random(7);
    /** How long a ball rubs on the wheel. Softer balls take longer. */ public double biteSeconds = 0.025;

    // ---- gaps between the rollers, like on the real robot: a ball in a gap only moves if another one pushes it, or by its own speed
    /** Where every ball is, in inches from the front: [place, speed]. Intake 0 to 8, a gap, transfer 9 to 15, a gap with the trigger at 16, and the wheel at 17. */ public boolean gaps = REAL_FEED; /** Feeds like the real robot did on Dec 29. False: one ball after another, evenly, whatever pushes. */ public static boolean REAL_FEED = !"no".equals(System.getProperty("realfeed")); public final List<double[]> chain = new ArrayList<>();
    /** How fast a ball slows down in a gap, and how fast the transfer gets it going, in inches per second per second. */ public double gapSlow = 15, transferGrip = REAL_FEED ? 150 : 15; /** The transfer motor's label says a ball goes 10 in/s, but there may be another gearbox. 2 is twice as fast. */ public double transferTimes = REAL_FEED ? 5 : 1; /** Where the transfer starts to touch a ball. On the real robot it only moved the first one (Dec 29). */ public double transferFrom = REAL_FEED ? 12.5 : 9; public static final double WIDE = 2.8;
    /** The next ball gets stuck next to another one, and only backing up helps. */ public int jamAt = -1; public boolean jammed = false; public int fellOut = 0;
    /** Like log 0006: with the intake pushing from behind too, a ball goes right through the closed trigger. So does one that was in the trigger's way when it closed. And a last ball rolls back while the transfer is off. */ public boolean weakTrigger = REAL_FEED; public double holdsFor = 0.05; public int forced = 0; private double squeezed = 0; private boolean pinched = false, wasOpen = false;
    private void weak(double dt) {
        boolean open = isGateOpen(); double front = chain.isEmpty() ? 0 : chain.get(0)[0];
        if (wasOpen && !open && front > 15.0) pinched = true; if (open || chain.isEmpty()) { pinched = false; squeezed = 0; } wasOpen = open;
        boolean pushed = front > 14.4 && transfer.real() > 0.5 && (pinched || (intake.real() > 0.5 && chain.size() > 1 && front - chain.get(1)[0] < WIDE + 0.3));
        squeezed = pushed ? squeezed + dt : Math.max(0, squeezed - dt); if (!open && squeezed > (pinched ? 0.1 : holdsFor)) { squeezed = 0; pinched = false; forced++; chain.remove(0); fire(); }
        if (chain.size() == 1 && transfer.real() == 0 && chain.get(0)[0] >= transferFrom && chain.get(0)[0] < 15) chain.get(0)[0] -= dt;
    }
    private void moveChain(double dt) {
        while (chain.size() > onBoard) chain.remove(chain.size() - 1);
        if (REAL_FEED && chain.isEmpty() && onBoard > 1) for (double at : new double[]{14.6, 10.8, 8.0, 5.2}) if (chain.size() < onBoard) chain.add(new double[]{at, 0});        // loaded by hand
        while (chain.size() < onBoard) chain.add(new double[]{chain.isEmpty() ? 14.6 : Math.min(0.5, chain.get(chain.size() - 1)[0] - WIDE), 0});
        boolean open = isGateOpen();
        for (double[] b : chain) {
            boolean in = b[0] < 8, up = b[0] >= transferFrom && b[0] < 15; double goal = in ? intakeSpin.w / 2 : transferSpin.w / 12 * transferTimes, grip = (in ? 800 : transferGrip * 4) * dt;
            if (in || up) b[1] += Math.max(-grip, Math.min(up && goal > b[1] ? transferGrip * dt : grip, goal - b[1]));
            else if (Math.abs(b[1]) > gapSlow * dt + 0.01) b[1] -= Math.signum(b[1]) * gapSlow * dt; else b[1] = -3;
            b[0] += b[1] * dt;
        }
        for (int i = chain.size() - 1; i > 0; i--) { double[] rear = chain.get(i), front = chain.get(i - 1); if (front[0] - rear[0] < WIDE) { front[0] = rear[0] + WIDE; if (rear[1] > front[1]) front[1] = rear[1]; else rear[1] = front[1]; } }
        if (!open && !chain.isEmpty() && chain.get(0)[0] > 14.6) { chain.get(0)[0] = 14.6; chain.get(0)[1] = 0; }
        for (int i = 1; i < chain.size(); i++) { double most = chain.get(i - 1)[0] - WIDE; if (chain.get(i)[0] > most) { chain.get(i)[0] = most; chain.get(i)[1] = Math.min(chain.get(i)[1], chain.get(i - 1)[1]); } }
        if (open && !chain.isEmpty() && chain.get(0)[0] >= 17) { chain.remove(0); fire(); }
        if (!chain.isEmpty() && chain.get(chain.size() - 1)[0] < -1 && intakeSpin.w < -2) { chain.remove(chain.size() - 1); onBoard--; fellOut++; }
    }

    // ---- balls
    public final List<double[]> floor = new ArrayList<>();           // x, y, and how much it weighs if it isn't 1 (a yellow one)
    /** When the hive tips, do the balls fall out on the floor? */ public boolean spills = false;
    private final java.util.ArrayDeque<Double> kinds = new java.util.ArrayDeque<>(), inCell = new java.util.ArrayDeque<>(java.util.Arrays.asList(1.65, 1.65, 1.65)); private final List<double[]> falling = new ArrayList<>();
    public int onBoard = 0, mostOnBoard = 0, pickedUp = 0, shot = 0, hits = 0, misses = 0, timesOverFour = 0; public final List<Double> overAt = new ArrayList<>();
    /** How wrong our guess of the ball's speed is. 0.03 means it leaves 3% faster than the code thinks. */
    public double speedError = 0, launchDegrees = 62;
    private final BallFlight flight = new BallFlight();
    private double feedProgress = 0, brakeWheelUntil = -1, intakeDragUntil = -1; private double nextNeeds;
    public final List<double[]> shots = new ArrayList<>();    // time, rpm, inches right of the middle of the opening, inches up from its edge (6 is perfect), hit
    private final List<double[]> flying = new ArrayList<>();  // lands at, hit

    // ---- hive, for one alliance
    public boolean red = true, audienceUp = true;
    public double weight = 3 * 1.65; public int tips = 0; public double tippingUntil = -1; public final List<Double> tipTimes = new ArrayList<>();

    // ---- rules
    public final List<String> broken = new ArrayList<>();
    public boolean mustBeStill = false;

    public PretendRobot(long seed) {
        random = PretendRobot.random(seed); World.current = world; org.firstinspires.ftc.teamcode.Settings.Turret.CHECKED = org.firstinspires.ftc.teamcode.Settings.Position.CHECKED = true; org.firstinspires.ftc.teamcode.Settings.Switches.SAVE_LOG_FILES = org.firstinspires.ftc.teamcode.Settings.Switches.LIVE_VIEW = false; nextNeeds = feedFirstSeconds;
        world.things.add(chassis);
        MotorSpec drive = MotorSpec.goBilda(13.7); FakeHub hd = layout == 2 ? hub2 : hub, hs = layout == 1 ? hub2 : hub;
        lf = new FakeMotor(hd, "lfm", drive, chassis.wheels[0], -1); lb = new FakeMotor(hd, "lbm", drive, chassis.wheels[1], -1);
        rf = new FakeMotor(hd, "rfm", drive, chassis.wheels[2], 1); rb = new FakeMotor(hd, "rbm", drive, chassis.wheels[3], 1);
        intakeSpin = new FakeMotor.Spin(4.2e-4, 0.05, 0.0004); intake = new FakeMotor(hs, "Intake", MotorSpec.goBilda(5.2), intakeSpin, 1);
        transferSpin = new FakeMotor.Spin(3e-4, 0.05, 0.0004); transfer = new FakeMotor(hs, "Transfer", MotorSpec.goBilda(5.2), transferSpin, 1);
        wheel = new FakeMotor.Spin(1.70e-4, 0.0249, 6e-5); MotorSpec bare = new MotorSpec(5293, 0.1442, 9.2, 0.25, 28);
        helper = new FakeMotor(hs, "RightShooter", bare, wheel, 1); helper.drivesLoad = false;
        shooter = new FakeMotor(hs, "LeftShooter", bare, wheel, 1); shooter.partner = helper;
        trigger = new FakeServo(hs, "Trigger", 0.5);          // somebody left it open, so the code really has to close it
        for (int i = 0; i < 2; i++) spinners[i] = new FakeSpinningServo(i == 0 ? hs : hub, "Turret" + (i + 1)); gears = new FakeTurretGears(hub, spinners); hub.isControlHub = true;
        // turret: 2150 ticks per turn means a 13.7 gearbox (384.5 ticks) and 5.6 to 1 on the ring
        turretSpin = new FakeMotor.Spin(0.03 / (5.6 * 5.6), 0.06, 0.004); turret = new FakeMotor(hs, "turret", drive, turretSpin, 1);
        pinpoint = new GoBildaPinpointDriver(hub, chassis);
        pinpoint.podLeft = 6.2 / 25.4; pinpoint.podForward = -32.9 / 25.4; pinpoint.sidewaysBackward = true;      // like the real robot
        all.addAll(hub.motors); all.addAll(hub2.motors);
        for (FakeMotor m : all) if (m != turret || org.firstinspires.ftc.teamcode.Settings.Names.TURRET_MOTOR.equals(turret.name)) map.put(m.name, m);
        map.put(trigger.name, trigger); for (FakeSpinningServo q : spinners) map.put(q.name, q);
        map.dcMotor.entrySet();
        map.put("Control Hub", new LynxModule(hub)); if (layout != 0) map.put("Expansion Hub 2", new LynxModule(hub2)); map.put("pinpoint", pinpoint);
        VoltageSensor v = new VoltageSensor() {
            public double getVoltage() { if (!hub.command() || !hub.answered) return 0; return Math.round(world.battery.volts * 1000) / 1000.0; }
            public Manufacturer getManufacturer() { return Manufacturer.Lynx; } public String getDeviceName() { return "Pretend battery"; }
            public String getConnectionInfo() { return "pretend"; } public int getVersion() { return 1; }
            public void resetDeviceConfigurationForOpMode() { } public void close() { }
        };
        map.voltageSensor.put("Control Hub", v);
        world.things.add(this);
    }

    /** The wheel of the real robot, from "2 Shooter Tuner" on Dec 29 at 2:10 PM. It's three times lighter than our first guess, and it rubs more. */
    public static void realNumbers() {
        org.firstinspires.ftc.teamcode.Settings.Shooter.KS = 1.0354; org.firstinspires.ftc.teamcode.Settings.Shooter.KV = 0.0024671; org.firstinspires.ftc.teamcode.Settings.Shooter.KA = 7.4233e-4;
        org.firstinspires.ftc.teamcode.Settings.Shooter.KP = 0.012372; org.firstinspires.ftc.teamcode.Settings.Counting.RPM_PER_BALL = 160; org.firstinspires.ftc.teamcode.Settings.Shooter.COAST = 2261.2;
    }
    double turretPushOk = 0;
    /** Where the shooter points, whatever turned it: the motor, the two servos or a hand. */ public double turretAngle() { return turretSpin.a / turretGear + Math.toRadians(gears.turret()); }
    public double wheelRpm() { return wheel.w * 60 / (2 * Math.PI); }

    public void place(double x, double y, double degrees) { chassis.x = x; chassis.y = y; chassis.h = Math.toRadians(degrees); chassis.vf = chassis.vl = chassis.w = 0; }
    public void setAlliance(boolean isRed) { red = isRed; audienceUp = isRed; weight = 3 * 1.65; }

    /** Take something out of the configuration, as if it had another name. Without its name, the trigger just hangs there and nothing holds the balls back. */
    public void unconfigure(String name) { if (name.equals(trigger.name)) hasTrigger = false; map.dcMotor.remove(name); for (HardwareDevice d : new ArrayList<>(map.getAll(HardwareDevice.class))) if (map.getNamesOf(d).contains(name)) map.remove(name, d); }

    @Override public void step(double dt) {
        double t = world.t;
        // the servo turret's cable reaches the chain at about 180 degrees to the left and 90 to the right
        if (gears.turret() > 180 || gears.turret() < -90) broke("the turret's cable reached the chain");
        // turret hard stops
        double limitNow = turretSpin.a < 0 && !Double.isNaN(turretLimitRight) ? turretLimitRight : turretLimit; if (Math.abs(turretSpin.a / turretGear) > limitNow) { turretSpin.a = Math.signum(turretSpin.a) * limitNow * turretGear; if (turretSpin.w * turretSpin.a > 0) { if (Math.abs(turretSpin.w) > 3) broke("turret hit its hard stop at speed"); turretSpin.w = 0; } if (Math.abs(turret.real()) > 0.3 && Math.signum(turret.power * turret.mounted) == Math.signum(turretSpin.a) && world.t > turretPushOk) broke(String.format("turret motor pushing %.2f into its hard stop", turret.real())); } else turretPushOk = world.t + 0.15;

        if (!falling.isEmpty()) for (Iterator<double[]> i = falling.iterator(); i.hasNext();) { double[] b = i.next(); if (t > b[0]) { i.remove(); if (spills) floor.add(new double[]{b[1], b[2], b[3]}); } }

        // pick up: a ball right in front of a robot whose intake is spinning in
        double in = intakeSpin.w / 30;                       // about 1 at half speed
        if (in > 0.4) for (Iterator<double[]> i = floor.iterator(); i.hasNext();) {
            double[] b = i.next(); double dx = b[0] - chassis.x, dy = b[1] - chassis.y;
            double fwd = dx * Math.cos(chassis.h) + dy * Math.sin(chassis.h), left = -dx * Math.sin(chassis.h) + dy * Math.cos(chassis.h);
            if (fwd > 7 && fwd < 11.5 && Math.abs(left) < 8.5 && t > intakeDragUntil && !jammed) {
                if (jamAt == onBoard) { jammed = true; jamAt = -1; continue; }
                i.remove(); onBoard++; pickedUp++; kinds.add(b.length > 2 ? b[2] : 1.0); intakeDragUntil = t + apart; drags.add(new double[]{t + ballSeconds, ballNm * (0.75 + 0.5 * ballDice.nextDouble())}); mostOnBoard = Math.max(mostOnBoard, onBoard);
                if (onBoard > 4) { timesOverFour++; overAt.add(t); }
            }
        }
        if (jammed && intake.real() < -0.3) jammed = false; if (jammed && intakeSpin.w > 0) intakeSpin.w = 0;
        // running backwards pushes a fifth ball back out
        if (intakeSpin.w < -8 && onBoard > 4) { onBoard--; floor.add(new double[]{chassis.x + 18 * Math.cos(chassis.h), chassis.y + 18 * Math.sin(chassis.h)}); }
        shake += -shake * dt / 0.02 + shakeNm * Math.sqrt(2 * dt / 0.02) * ballDice.nextGaussian(); drags.removeIf(d -> t > d[0]); double held = 0; for (double[] d : drags) held += d[1]; intakeSpin.extraNm = Math.max(-0.02, held + shake + (jammed ? 0.9 : onBoard >= 5 ? fiveNm : onBoard == 4 ? fullNm : onBoard == 3 ? threeNm : 0));

        // a ball that's up at the closed trigger stops the transfer (the real robot, Dec 29)
        if (onBoard == 0) atTrigger = Double.NaN; else if (Double.isNaN(atTrigger)) atTrigger = t + 0.3;
        if (gaps) { moveChain(dt); if (weakTrigger) weak(dt); atTrigger = !chain.isEmpty() && chain.get(0)[0] > 14.5 ? t - 1 : t + 1; }
        if (transferStalls && t > atTrigger && !isGateOpen() && transferSpin.w > 0) {
            transferSpin.w = 0;
            // The real robot, Dec 29: stuck at part power, the hub stops answering for 0.25 to 1.2 s at a time. At full power or off it doesn't.
            double stuckPower = Math.abs(transfer.real()); if (partPowerSilencesHub && stuckPower > 0.01 && stuckPower < 0.98 && t > quietAgain) { transfer.hub.silence(0.25); quietAgain = t + 0.3; hubDrops++; }
        }

        // feed: the transfer pushes balls into the wheel, no matter what the code meant. Unless the trigger is in the way.
        double feed = isGateOpen() ? transferSpin.w / 100 : 0;       // about 1 at full speed
        if (gaps) feedProgress = 0; else if (feed > 0.15 && onBoard > 0) {
            feedProgress += feed * dt;
            if (feedProgress > nextNeeds) { feedProgress = 0; nextNeeds = feedGapSeconds * (1 + 0.12 * random.nextGaussian()); fire(); }
        } else if (feed < 0.05 && feedProgress > 0) feedProgress = Math.max(0, feedProgress - 0.2 * dt);
        if (t > brakeWheelUntil) wheel.extraNm = 0;

        for (Iterator<double[]> i = flying.iterator(); i.hasNext();) { double[] f = i.next(); if (t > f[0]) { i.remove(); land(f[1] > 0, f[2] > 0, f[3]); } }

        if (mustBeStill) {
            for (FakeMotor m : all) if (m.real() != 0) broke(m.name + " was powered when nothing may move");
            for (FakeSpinningServo q : spinners) if (q.isTurning()) broke(q.name + " was turning when nothing may move");
            // Closing it when INIT is pressed is fine, because our other program does that too. Once, and only that.
            if (trigger.goal < Math.min(1, org.firstinspires.ftc.teamcode.Settings.Trigger.CLOSED)) broke("the trigger was told to open when nothing may move");
            if (trigger.commandsSent > 1) broke("the trigger was told to move more than once when nothing may move");
        }
    }

    public boolean isGateOpen() { return !hasTrigger || trigger.at < gapStarts; }
    /** The SDK does this between two programs. The servos lose their power, and stay where they are. */
    public void betweenPrograms() { trigger.goLimp(); trigger.commandsSent = 0; for (FakeSpinningServo q : spinners) q.goLimp(); java.util.Arrays.fill(hub.extraSignal, false); java.util.Arrays.fill(hub2.extraSignal, false); }

    /** A ball that rolls into the wheel while it stands still turns it. */ public boolean pushesWheel = false;
    private void fire() {
        if (pushesWheel && wheelRpm() < 100) wheel.w = 40; double rpm = wheelRpm(); double kind = kinds.size() >= onBoard ? kinds.poll() : 1; onBoard--; shot++;
        double seconds = biteSeconds, joules = ballJoules * Math.max(0.5, 1 + 0.12 * random.nextGaussian()) * Math.max(0.1, (rpm * rpm) / 9e6);
        wheel.extraNm = joules / Math.max(20, wheel.w) / seconds; brakeWheelUntil = world.t + seconds;
        // Where does it go? Fly it: straight out of the turret, plus the robot's own speed, plus some luck.
        Hive hive = new Hive(red ? Alliance.RED : Alliance.BLUE, audienceUp ? HiveSide.AUDIENCE : HiveSide.REAR);
        double aim = chassis.h + turretAngle() + Math.toRadians(1) * random.nextGaussian();
        double up = Math.toRadians(launchDegrees) + Math.toRadians(1) * random.nextGaussian();
        double speed = 0.085 * rpm * (1 + speedError + 0.012 * random.nextGaussian()), level = speed * Math.cos(up);
        boolean front = hive.facing(chassis.y);
        boolean crossed = flight.fly(chassis.x + exitForward * Math.cos(aim), chassis.y + exitForward * Math.sin(aim), exitHeight,
                chassis.fieldVx() + level * Math.cos(aim), chassis.fieldVy() + level * Math.sin(aim), speed * Math.sin(up), hive);
        boolean hit = front && crossed && Hive.fits(flight.right, flight.up, 1.4);
        shots.add(new double[]{world.t, rpm, crossed ? flight.right : 99, crossed ? flight.up : 99, hit ? 1 : 0});
        flying.add(new double[]{world.t + (crossed ? flight.time : 0.7), hit ? 1 : 0, audienceUp ? 1 : 0, kind});
        if (mustBeStill) broke("shot a ball when nothing may move");
    }

    private void land(boolean hit, boolean atAudience, double kind) {
        if (hit && atAudience == audienceUp && world.t > tippingUntil) {
            hits++; weight += kind; inCell.add(kind);
            if (weight > 7.94) { spill(); tips++; tipTimes.add(world.t); weight = 0; audienceUp = !audienceUp; tippingUntil = world.t + 1.0; }
        } else misses++;
    }

    /** They roll out of the low end, onto the tiles between the hive and the wall. Where exactly is a guess. */
    private void spill() {
        double side = audienceUp ? -1 : 1, middle = red ? -12.75 : 12.75;
        while (!inCell.isEmpty()) { double kind = inCell.poll(); falling.add(new double[]{world.t + 1.5, middle + 6 * random.nextGaussian(), side * (34 + 34 * random.nextDouble()), kind}); }
    }

    public void broke(String what) { if (broken.isEmpty() || !broken.get(broken.size() - 1).endsWith(what)) broken.add(String.format("%.2f s: %s", world.t, what)); }
}
