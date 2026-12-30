package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.aim.AimSettings;
import org.firstinspires.ftc.teamcode.aim.TurnToAim;
import org.firstinspires.ftc.teamcode.shared.Alliance;
import org.firstinspires.ftc.teamcode.shared.HiveSide;
import org.firstinspires.ftc.teamcode.shared.Motion;
import org.firstinspires.ftc.teamcode.shared.Pose;
import org.firstinspires.ftc.teamcode.shared.ShotPlan;
import org.firstinspires.ftc.teamcode.shared.Snapshot;
import org.firstinspires.ftc.teamcode.telemetry.LiveData;

import java.util.ArrayList;
import java.util.List;

/**
 * The whole robot. TeleOp, autonomous and the test programs all use this one class.
 *
 * Every loop goes:
 *   robot.look()      read every sensor once
 *   ...decide...      the program says what it wants (drive, intake, shoot)
 *   robot.act()       send it to the motors
 *
 * Reading everything at the start means every decision in a loop uses the same numbers.
 * look() never moves anything, so it's safe to call during INIT. act() is only for after START.
 * (Making a Robot closes the trigger servo. That's the only thing that may move in INIT.)
 */
public final class Robot {
    public final Drive drive;
    public final Position position;
    public final Intake intake;
    public final Transfer transfer;
    public final Trigger trigger;
    private final BackUp backUp = new BackUp();
    public final Shooter shooter;
    public final Turret turret;
    public final BallTracker balls = new BallTracker();
    private final CountCheck countCheck = new CountCheck();
    public final HiveTracker hive = new HiveTracker();
    public final Shooting shooting = new Shooting();

    /** Stop for a second after the ball that should tip the hive, so the driver can look. Autonomous turns this off. */
    public boolean pauseForTip = true;

    /** Everything we know right now. */
    public final Snapshot now = new Snapshot();
    /** How to shoot from here. */
    public final ShotPlan plan = new ShotPlan();
    /** Warnings about things that are missing or broken. Shown on the Driver Station. */
    public final List<String> problems = new ArrayList<>();

    /** Saves every loop to a file, and shows it on the laptop. Nothing else here needs it. */
    private final LiveData live = new LiveData();

    private final List<LynxModule> hubs;
    private final VoltageSensor battery;
    private final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime sinceBattery = new ElapsedTime();
    private final ElapsedTime sinceFeedStarted = new ElapsedTime();
    private final ElapsedTime sinceFed = new ElapsedTime(0);
    private final ElapsedTime sinceNotPushingOut = new ElapsedTime();
    private final ElapsedTime sinceWantedToFeed = new ElapsedTime(0);
    private final SimpleAim simpleAim = new SimpleAim();
    private final SmartAim smartAim = new SmartAim();

    private double dt;
    private double lastTime;
    private double lastReadAt;              // when the hubs answered, not when the loop started
    private final ElapsedTime sinceHubsAnswered = new ElapsedTime();
    private final ElapsedTime sinceAmps = new ElapsedTime();
    private final SwitchMenu switches = new SwitchMenu();
    private boolean hubsAnswered = true;
    private boolean hubDead;
    private boolean turretWasBroken;        // the last time every hub answered
    private int lastOnBoard;
    private double sinceReading;            // seconds since the hubs last gave us real numbers
    private final double[] analogVolts = new double[8];     // 0 to 3 are on the Control Hub, 4 to 7 on the Expansion Hub
    private boolean readTransferNext;
    private boolean shotNow;
    private boolean ballInNow;
    private boolean tippedNow;
    private boolean noWayIn;                // the smart aim says no ball can go in from here, for example too close
    private boolean feedingBefore;
    private boolean pushingBefore;          // the intake was pushing balls up to the wheel
    private int shotsBeforeFeed;
    private boolean fullBeforeFeed;
    private final ElapsedTime sinceNotA = new ElapsedTime();
    private boolean oldA = true;            // this press of A already counted, or it started before INIT

    // What the program is asking for
    private Motion wantedMotion;            // null means use the stick powers instead
    private double stickForward;
    private double stickLeft;
    private double stickTurn;
    private Intake.Ask intakeAsk = Intake.Ask.OFF;
    private boolean feedAnyway;
    private boolean feedSoon;
    private boolean byHand;                 // "Feed Study" says exactly what the intake and the transfer do
    private double handIntake;
    private double handTransfer;
    private boolean handTrigger;
    private double wheelRpm;
    private double hoodPosition;

    /** The name is what the saved file gets called. */
    public Robot(HardwareMap hardwareMap, String programName) {
        Measured.load();

        // Ask each hub for all its readings in one message. It's about ten times faster than one at a time.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
        if (battery != null) now.batteryVolts = battery.getVoltage();

        drive = new Drive(hardwareMap, problems);
        position = new Position(hardwareMap, problems);
        intake = new Intake(hardwareMap, problems);
        transfer = new Transfer(hardwareMap, problems);
        trigger = new Trigger(hardwareMap, problems);       // this closes it. Nothing else moves until START
        shooter = new Shooter(hardwareMap, problems);
        turret = new Turret(hardwareMap, problems);
        if (turret.isMissing()) problems.add("Not using the turret, so the whole robot will turn to aim. Is the turret TIED TO THE FRONT? If it's loose, press STOP.");

        now.mode = programName;
        live.start(hardwareMap, programName);
    }

    // ------------------------------------------------------------------ starting a match

    /** Autonomous calls this. The robot must be sitting still at this spot. */
    public void startMatch(Alliance alliance, Pose start, int ballsLoaded) {
        now.alliance = alliance;
        hive.startMatch(alliance);
        balls.setOnBoard(ballsLoaded);
        position.startAt(start);
    }

    /**
     * TeleOp calls this. It keeps everything the last program knew. Returns false if there was nothing to keep, or if
     * the robot isn't where that program left it. Then somebody should check the color too.
     */
    public boolean carryOn() {
        if (!MatchMemory.isFresh()) {
            hive.startMatch(now.alliance);
            return false;
        }
        now.alliance = MatchMemory.alliance;
        hive.carryOn(MatchMemory.alliance, MatchMemory.hiveUp, MatchMemory.hiveWeight);
        balls.setOnBoard(MatchMemory.ballsOnBoard);
        if (MatchMemory.poseGood) return position.keepGoing(MatchMemory.pose);
        position.forget(MatchMemory.whyLost);      // so the driver still sees why
        return true;
    }

    /** Call every loop, so the next program knows the latest even if this one gets stopped early. */
    public void saveForNextProgram(boolean isAuto) {
        MatchMemory.alliance = now.alliance;
        MatchMemory.pose = position.getPose();
        MatchMemory.poseGood = position.isGood();
        MatchMemory.whyLost = position.getWhyLost();
        MatchMemory.ballsOnBoard = balls.getOnBoard();
        MatchMemory.hiveUp = hive.getUp();
        MatchMemory.hiveWeight = hive.getWeight();
        MatchMemory.savedAtMillis = System.currentTimeMillis();
        MatchMemory.fromAuto = isAuto;
    }

    public void setAlliance(Alliance alliance) {
        if (alliance == now.alliance) return;       // or we'd forget which end of the hive is up
        now.alliance = alliance;
        hive.startMatch(alliance);
    }

    /**
     * Every program calls this over and over during INIT. It reads the sensors, shows what's wrong, and lets you tell
     * the turret where the front is. It never moves anything.
     */
    public void initTask(Gamepad gamepad, Telemetry telemetry) {
        look();
        // It has to be held, because A is also the shoot button, and a quick tap before the match would ruin the aim.
        if (!gamepad.a || gamepad.start) {
            sinceNotA.reset();
            oldA = false;
        }
        if (!turret.isMissing()) {
            if (sinceNotA.seconds() > 1.0 && !oldA && !turret.isLeftAlone()) oldA = turret.setFrontHere();
            telemetry.addData("Turret", turret.describe());
        }
        showWarnings(telemetry);
    }

    /**
     * Call it in start(), so a button pressed during INIT doesn't do anything after PLAY.
     * (The SDK's resetEdgeDetection() counts a button that's still held down as a new press, and the robot would drive off.)
     */
    public static void forgetPresses(Gamepad pad) {
        pad.aWasPressed();      // asking is what makes it forget
        pad.bWasPressed();
        pad.xWasPressed();
        pad.yWasPressed();
        pad.dpadUpWasPressed();
        pad.dpadDownWasPressed();
        pad.dpadLeftWasPressed();
        pad.dpadRightWasPressed();
        pad.leftBumperWasPressed();
        pad.rightBumperWasPressed();
        pad.leftStickButtonWasPressed();
        pad.rightStickButtonWasPressed();
        pad.startWasPressed();
    }

    /** Circle (B), on both gamepads, also while somebody holds START. For everything that says "circle stops it": that has to work for anybody. */
    public static boolean circleWasPressed(OpMode op) {
        boolean first = op.gamepad1.bWasPressed(), second = op.gamepad2.bWasPressed();
        return first || second;
    }

    public void showWarnings(Telemetry telemetry) {
        for (String warning : getWarnings()) telemetry.addLine("! " + warning);
    }

    // ------------------------------------------------------------------ 1. look

    /** Read every sensor once, and work out what it means. Never moves anything. */
    public void look() {
        live.timer().loopStart();
        double time = clock.seconds();
        dt = time - lastTime;
        lastTime = time;

        // One message to each hub gets every encoder and speed. If a hub didn't answer, the SDK hands us
        // zeros, and a turret that thinks it's at 0 would swing. So on that loop, change nothing.
        hubsAnswered = true;
        boolean everyHub = true;
        double wiresAt = time;
        for (LynxModule hub : hubs) {
            LynxModule.BulkData data = hub.getBulkData();
            if (data.isFake()) hubsAnswered = everyHub = false;
            if (hub.isParent()) wiresAt = clock.seconds();
            // The same message also has the analog sockets, so the turret's position wires cost no extra time.
            for (int i = 0; i < 4; i++) analogVolts[(hub.isParent() ? 0 : 4) + i] = data.isFake() ? Double.NaN : data.getAnalogInputVoltage(i);
        }
        double readAt = clock.seconds();
        // After a silence, the shooter has to know how long it was, or it thinks the wheel is still going the old speed.
        sinceReading += dt;
        double shooterDt = dt;
        if (hubsAnswered) {
            shooterDt = sinceReading;
            sinceReading = 0;
            sinceHubsAnswered.reset();
            if (shooterDt > dt) {
                Motor.hubCameBack();
                trigger.hubCameBack(shooterDt);
            }
            if (hubDead && !turretWasBroken) turret.tryAgain();     // it only looked broken because its hub was gone
            turretWasBroken = turret.isBroken();
        }
        // Silent for half a second means it's unplugged. Carry on with whatever is on the other hub.
        hubDead = sinceHubsAnswered.seconds() > 0.5;
        if (hubDead) hubsAnswered = true;
        // (The transfer also runs while we're picking up, but then the trigger is closed and nothing gets to the wheel.)
        // The trigger stays open a moment after we stop feeding, so one more can still roll into the wheel.
        boolean feedingLately = sinceFed.seconds() < 0.5;
        if (isFeeding()) sinceFed.reset();

        // The shooter goes first, because its math needs even timing. It reads the speed and sets the
        // power in one go. Its target is 0 until a program asks for something, so nothing moves in INIT.
        // The battery gets read more while shooting, because the voltage dips and we'd mistake it for a ball.
        double wait = feedingLately || byHand ? 0 : 0.1;
        if (battery != null && sinceBattery.seconds() > wait) {
            double volts = battery.getVoltage();
            if (volts > 6) now.batteryVolts = volts;    // a hub that isn't answering says 0
            sinceBattery.reset();
        }
        shotNow = false;
        int cameIn = 0;
        if (hubsAnswered) {
            // (A dead hub says 0 for everything, and that would look like shots.)
            // A slow answer makes this loop's numbers newer than its start. Count from answer to answer, or the wheel seems to lose speed.
            double wheelDt = readAt - lastReadAt;
            lastReadAt = readAt;
            shotNow = shooter.update(wheelDt, now.batteryVolts, feedingLately && !hubDead && !byHand, !byHand || !handTrigger);
            // While we're feeding with the robot parked, balls moving from the intake to the transfer
            // also slow the intake. Those were already counted, unless we thought we were out.
            boolean ourOwn = shooting.isFeeding() && intakeAsk == Intake.Ask.OFF && balls.getOnBoard() > 0;
            // A hub made us wait? Then the last numbers from the intake can't be trusted, and a 0 could look like a ball.
            if (hubDead || dt > 0.1 || shooterDt > dt) intake.hubWasSilent();
            boolean bump = intake.checkForBall(dt, now.batteryVolts) && !ourOwn;
            boolean before = transfer.hasBallAtTrigger();
            transfer.update();
            // When the transfer turns off, the battery jumps back up. With no encoder on the intake that would look like a ball.
            if (!before && transfer.hasBallAtTrigger() && intake.hasNoEncoder()) intake.hubWasSilent();
            cameIn = countCheck.check(balls.getOnBoard(), bump, intake, transfer) - balls.getOnBoard();
        }
        // Our turret's position wires can miss a loop. A turret motor's encoder can't, because 0 would look like a place.
        if (hubsAnswered || turret.hasWires()) turret.look(dt, analogVolts, clock.seconds() - wiresAt, everyHub);
        position.update(drive.getEffort(), drive.getExpectedMotion(position.getPose().heading));
        ballInNow = cameIn > 0;
        balls.update(cameIn, shotNow, isFeeding(), !shooter.getWheel().isEncoderDead(), backUp.isBackingUp());
        if (balls.getOnBoard() == 0 && lastOnBoard > 0) transfer.robotIsEmpty();
        lastOnBoard = balls.getOnBoard();

        tippedNow = false;
        if (shotNow) {
            now.lastShotTime = time;
            tippedNow = hive.addShot();
        }
        readAmps();
        fillSnapshot(time);
        live.timer().did("read sensors");
        aimTask();
        live.timer().did("aim");
    }

    /** Nice to see in practice when something rubs or jams. Each reading costs 2 ms, so only now and then. */
    private void readAmps() {
        if (byHand && sinceAmps.seconds() > 0.04) {
            sinceAmps.reset();
            now.transferAmps = transfer.getAmps();
        }
        if (Settings.Switches.COMPETITION || byHand || isFeeding() || sinceAmps.seconds() < 0.25) return;
        sinceAmps.reset();
        readTransferNext = !readTransferNext;
        if (readTransferNext) now.transferAmps = transfer.getAmps();
        else now.shooterAmps = shooter.getWheel().getAmps();
    }

    /** Work out how to shoot from here. Falls back to the simple aim whenever the smart one can't do its job. */
    private void aimTask() {
        simpleAim.solve(now, plan);
        plan.chance = Double.NaN;
        boolean canBeSmart = Settings.Switches.SMART_AIM && now.poseGood && shooter.getWheel().isControllingSpeed();
        noWayIn = canBeSmart && !smartAim.solve(now, plan, turret);
        if (noWayIn) plan.confident = false;
    }

    /** Call after changing the numbers in AimSettings. Takes a moment, so not during a match. */
    public void rebuildAim() {
        smartAim.rebuild();
    }

    private void fillSnapshot(double time) {
        now.time = time;
        now.loopMs = dt * 1000;
        now.hiveUp = hive.getUp();
        now.pose = position.getPose();
        now.motion = position.getMotion();
        now.poseGood = position.isGood();

        Flywheel wheel = shooter.getWheel();
        now.wheelTargetRpm = wheel.getTarget();
        now.wheelRpm = wheel.getRpm();
        now.wheelRawRpm = wheel.getHubRpm();
        now.shooterPower = wheel.getPower();
        now.wheelReady = shooter.isReady();

        now.turretTarget = turret.getTarget();
        now.turretAngle = turret.getAngle();
        now.turretRate = turret.getRate();
        now.turretReady = turret.isReady();
        now.hoodTarget = Settings.Names.HOOD_SERVO.isEmpty() ? Double.NaN : hoodPosition;

        now.intakePower = intake.getPower();
        now.intakeSpeed = intake.getSpeed();
        now.intakeAmps = intake.getAmps();
        now.transferPower = transfer.getPower();
        now.transferSpeed = transfer.getSpeed();
        now.triggerOpen = trigger.isOpen();

        now.ballsOnBoard = balls.getOnBoard();
        now.ballsTakenIn = balls.getTakenIn();
        now.shotsCounted = balls.getShots();
    }

    // ------------------------------------------------------------------ 2. ask

    /** Drive with powers from the sticks, -1 to 1. */
    public void drivePowers(double forward, double left, double turn) {
        wantedMotion = null;
        stickForward = forward;
        stickLeft = left;
        stickTurn = turn;
    }

    /** Drive at a real speed over the field. */
    public void driveMotion(Motion motion) {
        wantedMotion = motion;
    }

    /** Where it's driving itself right now. Null while the sticks drive. */
    public Motion getWantedMotion() {
        return wantedMotion;
    }

    /** Drive to a spot, or hold it. Returns true when we're there. */
    public boolean driveTo(Pose spot, double topSpeed) {
        driveMotion(GoTo.spot(spot, now.pose, now.motion, topSpeed));
        return GoTo.isThere(spot, now.pose, now.motion);
    }

    /**
     * How fast the whole robot should turn to aim, in radians per second. Left is positive. 0 when the turret can reach.
     * The math is in aim/TurnToAim.
     */
    public double getTurnToAim() {
        double off = turret.canTurn() ? turret.getOutOfReach() : Pose.wrap(plan.turretAngle - turret.getMin());
        return off == 0 ? 0 : TurnToAim.turnSpeed(off, plan.turretRate, now.motion.turn);
    }

    /** Drive through a list of spots. Slows down only for the last one. Returns true at the end. */
    public boolean driveThrough(PathFollower path, double topSpeed) {
        driveMotion(path.next(now.pose, now.motion, topSpeed));
        return path.isDone(now.pose, now.motion);
    }

    public void askIntake(Intake.Ask ask) {
        intakeAsk = ask;
    }

    /** Spin up and turn the turret for this shot, but don't feed yet. */
    public void aim(ShotPlan shot) {
        wheelRpm = shot.wheelRpm;
        hoodPosition = shot.hood;
        turret.setTarget(shot.turretAngle, shot.turretRate);
    }

    /** Set only the wheel. The turret stays where it was asked to be. */
    public void spin(double rpm) {
        wheelRpm = rpm;
    }

    /** Aim and shoot. Call every loop while shooting. */
    public void shoot(Shooting.Style style) {
        shoot(style, true);
    }

    /** @param mayStart false to get everything ready, but not start to push yet */
    public void shoot(Shooting.Style style, boolean mayStart) {
        if (now.poseGood) aim(plan);
        else spin(plan.wheelRpm);       // we don't know where the hive is, so leave the turret where it is
        shooting.update(style, mayStart, isReadyToShoot(style), plan.confident && now.poseGood, isWorthTrying(),
                now.poseGood ? plan.reason : "Position lost. Press Y for the backup shots",
                shotNow, isOutOfBalls(), ballInNow, tippedNow && pauseForTip, isPointed());
    }

    /** Get ready for a shot with fixed numbers instead of the aim. {wheel RPM, turret degrees, hood position} */
    public void aimFixed(double[] shot) {
        wheelRpm = shot[0] * (1 + Settings.Shooter.SPEED_TRIM);
        hoodPosition = shot[2];
        turret.setTarget(Math.toRadians(shot[1] + Settings.Turret.TRIM_DEGREES), 0);
    }

    /** Shoot with fixed numbers instead of the aim. For the backup spots. */
    public void shootFixed(double[] shot) {
        aimFixed(shot);
        // If the turret can't turn that far (or at all), the driver has to turn the robot for the corner shots, so trust them.
        boolean aimed = turret.isAsCloseAsItGets();
        shooting.update(Shooting.Style.ALWAYS, true, shooter.isReady() && aimed, true, aimed, "",
                shotNow, isOutOfBalls(), ballInNow, false, aimed);
    }

    public void stopShooting() {
        shooting.stop();
    }

    /** Feed right now no matter what. For the driver's right trigger. */
    public void setFeedAnyway(boolean on) {
        feedAnyway = on;
    }

    /** We're about to feed by hand, so open the trigger already. That takes a moment. Turn it off again afterward. */
    public void setFeedSoon(boolean on) {
        feedSoon = on;
    }

    /**
     * Run the intake and the transfer with exactly these powers, with the trigger open or closed. Nothing stops at four, waits for
     * the trigger, or counts shots. Only for "Feed Study". Call stopByHand() to go back to normal.
     */
    public void runByHand(double intakePower, double transferPower, boolean triggerOpen) {
        byHand = true;
        handIntake = intakePower;
        handTransfer = transferPower;
        handTrigger = triggerOpen;
    }

    public void stopByHand() {
        byHand = false;
    }

    /** We've been feeding and nothing comes out. Until the trigger is open that can't be true yet, it's still about last time. */
    private boolean isOutOfBalls() {
        return isFeeding() && balls.isEmpty();
    }

    private boolean isReadyToShoot(Shooting.Style style) {
        // The smart aim already looked at the real wheel speed and turret angle to get this chance.
        // The quick button settles for less, because waiting costs time too.
        if (!Double.isNaN(plan.chance)) {
            return plan.confident || (style == Shooting.Style.FAST && plan.chance >= AimSettings.quickFireChance);
        }
        return shooter.isReady() && turret.isReady();
    }

    /**
     * Is there any point in shooting? Not perfect, but close: right side of the hive, turret nearly there, wheel
     * nearly there. X gives up waiting for perfect after a while, but it never shoots at nothing.
     */
    private boolean isWorthTrying() {
        // When the wheel is too fast, always wait. It coasts down by itself, and until then every ball goes too far.
        double speed = shooter.getWheel().getBestGuess();
        boolean wheelClose = speed > 0.9 * now.wheelTargetRpm && speed < now.wheelTargetRpm + Settings.Shooter.READY_RPM;
        return isPointed() && wheelClose;
    }

    private boolean isPointed() {
        double turretOff = Math.abs(turret.getTarget() - turret.getAngle()) + Math.abs(turret.getOutOfReach());
        return now.poseGood && !noWayIn && SimpleAim.isOnGoodSide(now) && turretOff < Math.toRadians(8);
    }

    // ------------------------------------------------------------------ 3. act

    /** Send everything to the motors. Only call this after START. */
    public void act() {
        live.timer().did("decide");
        // Driving itself with a lost position means driving into something. Stop instead.
        if (wantedMotion != null && !now.poseGood) wantedMotion = Motion.STOPPED;
        if (wantedMotion != null) drive.setMotion(wantedMotion, now.pose.heading, now.batteryVolts);
        else drive.setPowers(stickForward, stickLeft, stickTurn);

        shooter.setTarget(wheelRpm);
        shooter.setHood(hoodPosition);
        if (!now.poseGood) turret.stopFollowing();
        if (hubsAnswered || turret.hasWires()) turret.act();
        else turret.stop();         // it can't see where it is, so don't let it keep turning

        // The trigger opens as soon as somebody asks to shoot, because that takes a moment. It stays open until they stop
        // asking. But not while the intake is pulling balls in, because then they'd run right into the wheel. So
        // then it stays closed until the shot is ready. (Half a second between two balls still counts as shooting.)
        boolean wantToFeed = wantsToFeed();
        if (byHand) {
            trigger.setOpen(handTrigger);
            intake.runByHand(handIntake);
            transfer.runByHand(handTransfer, handTrigger);
            feedingBefore = false;
            live.timer().did("write motors");
            live.update(now);
            return;
        }
        if (wantToFeed) sinceWantedToFeed.reset();
        boolean askedToShoot = feedAnyway || feedSoon || shooting.isOn();
        boolean pullingIn = intake.getState() == Intake.State.IN;
        trigger.setOpen(wantToFeed || (askedToShoot && (!pullingIn || sinceWantedToFeed.seconds() < 0.5)));

        // Never push balls into a trigger that's still opening.
        boolean feeding = wantToFeed && trigger.isOpen();
        if (feeding && !feedingBefore) {
            sinceFeedStarted.reset();
            pushingBefore = false;
            shotsBeforeFeed = balls.getShots();
            fullBeforeFeed = balls.isFull();
        }
        if (feedingBefore && !feeding && balls.getOnBoard() > 0) transfer.ballStaysAtTrigger();
        feedingBefore = feeding;

        Intake.Ask ask = intakeAsk;
        boolean pushing = true;
        boolean alreadyPullingIn = ask == Intake.Ask.IN && !balls.isFull() && !intake.isJammed();
        if (feeding && ask != Intake.Ask.OUT) {
            if (!alreadyPullingIn) {
                // The transfer sends the first ball alone. The others need the intake to push them up. With four on board it waits for
                // that first one to be out, so it can't grab a fifth. If we didn't feel it, it's surely out by now.
                pushing = !fullBeforeFeed || balls.getShots() > shotsBeforeFeed
                        || sinceFeedStarted.seconds() > Settings.Transfer.INTAKE_WAIT_SECONDS;
                ask = pushing ? Intake.Ask.PUSH : Intake.Ask.OFF;
            }
            // From now on the balls come close together, so the wheel gets a little extra push. With four, we know when the next one comes.
            // With less, or when we haven't felt the first one, it starts with the next one that we feel. Or the wheel gets too fast for nothing.
            boolean firstIsOut = balls.getShots() > shotsBeforeFeed || shooter.getWheel().isEncoderDead();
            boolean startsNow = pushing && !pushingBefore && fullBeforeFeed && firstIsOut;
            if (Settings.Transfer.FULL_PUSH && pushing && (startsNow || shotNow) && balls.getOnBoard() > 0) {
                shooter.getWheel().ballsAreComing(startsNow ? Settings.Shooter.BURST_FROM : 0);
            }
            pushingBefore = pushing;
        }
        // A ball that stays behind is in a gap between the rollers. Back up a little, and then push it again.
        // (When the driver holds the feed trigger, there may be one that we didn't count.)
        int mayHave = feedAnyway ? Math.max(1, balls.getOnBoard()) : balls.getOnBoard();
        backUp.update(feeding && intakeAsk != Intake.Ask.OUT, mayHave, balls.getShots() > shotsBeforeFeed, shotNow || ballInNow || !pushing);
        if (backUp.isIntakeBackingUp()) ask = Intake.Ask.OUT;
        else if (backUp.isBackingUp() && !alreadyPullingIn) ask = Intake.Ask.OFF;
        intake.update(ask, balls.isFull());
        // Pushing out always empties the robot, whichever program asked for it.
        if (intakeAsk != Intake.Ask.OUT) sinceNotPushingOut.reset();
        else if (sinceNotPushingOut.seconds() > Settings.Intake.PUSH_OUT_SECONDS) balls.setOnBoard(0);

        transfer.setBattery(now.batteryVolts);
        if (backUp.isBackingUp()) transfer.setState(Transfer.State.OUT);
        else if (feeding) transfer.setState(Transfer.State.FEED);
        else if (wantToFeed) transfer.setState(Transfer.State.OFF);         // waiting for the trigger
        else if (intakeAsk == Intake.Ask.OUT) transfer.setState(Transfer.State.OUT);
        else if (intake.getState() == Intake.State.IN && trigger.isClosed()) transfer.setState(Transfer.State.PICKUP);
        else transfer.setState(Transfer.State.OFF);

        live.timer().did("write motors");
        live.update(now);
    }

    /** Everything that's wrong, for the Driver Station. */
    public List<String> getWarnings() {
        List<String> all = new ArrayList<>(problems);
        if (hubDead) all.add("A hub stopped answering. Check its power and its cables.");
        if (!Settings.Position.CHECKED && !position.isMissing()) {
            all.add("The robot won't use its position until you do parts 1 and 2 of \"5 Position Check\".");
        }
        if (!turret.getProblem().isEmpty()) all.add(turret.getProblem());
        if (Settings.Position.CHECKED && !position.isMissing() && Settings.Position.FORWARD_POD_LEFT_MM == 0
                && Settings.Position.SIDEWAYS_POD_FORWARD_MM == 0) {
            all.add("Do part 3 of \"5 Position Check\". Until then, the position can be off by many inches after the robot turns.");
        }
        if (intake.isJammed()) all.add("INTAKE JAMMED. Push the balls out with the left bumper.");
        if (shooter.getWheel().isStuck()) all.add("THE SHOOTER WHEEL IS STUCK. Turn the robot off, and take out what's holding it.");
        else if (shooter.getWheel().isEncoderDead()) all.add("The shooter's encoder isn't moving. Using plain power, and shots aren't counted.");
        else if (shooter.getWheel().isUsingOtherEncoder()) {
            all.add("The encoder on " + Settings.Names.SHOOTER + " isn't counting, so we go by the one on " + Settings.Names.SHOOTER_HELPER + ". That works fine.");
        }
        if (position.getJumps() > 0) all.add("The Pinpoint lost its place (" + position.getJumps() + " so far). Check its wire.");
        if (!live.problem().isEmpty()) all.add(live.problem());
        if (!Measured.getProblem().isEmpty()) all.add(Measured.getProblem());
        String off = switches.whatsOff();
        if (!off.isEmpty()) all.add("Turned off: " + off);
        return all;
    }

    /** Everything off, right now. */
    public void stop() {
        drivePowers(0, 0, 0);
        stopByHand();
        stopShooting();
        setFeedAnyway(false);
        setFeedSoon(false);
        askIntake(Intake.Ask.OFF);
        spin(0);
        drive.stop();
        intake.stop();
        transfer.setState(Transfer.State.OFF);
        trigger.setOpen(false);
        turret.stop();
        turret.remember();
        shooter.setTarget(0);
        shooter.update(0.01, now.batteryVolts, false, true);
        live.stop();
    }

    /** True while the transfer is really pushing balls into the wheel, or backing up to push the last ones again. */
    public boolean isFeeding() {
        return transfer.getState() == Transfer.State.FEED || backUp.isBackingUp();
    }

    /** The shot is ready, or the driver said so. It's not feeding yet if the trigger is still opening. */
    public boolean wantsToFeed() {
        return feedAnyway || shooting.isFeeding();
    }

    /** True on the one loop where a shot was noticed. */
    public boolean didShoot() {
        return shotNow;
    }

    /**
     * The shot counter didn't count this ball, so count it now. Then it gets a line in the shot log. Only for the programs
     * that feed by hand, like "Feed Study" and "One Ball".
     *
     * @param when about when it left, on the same clock as now.time
     */
    public void addShotWeMissed(double when) {
        balls.addShotWeMissed();
        now.lastShotTime = when;
        now.shotsCounted = balls.getShots();
        now.ballsOnBoard = balls.getOnBoard();
    }

    /** True on the one loop where a shot should have tipped the hive. */
    public boolean didTip() {
        return tippedNow;
    }

    public double getDt() {
        return dt;
    }

    /** The hive's other end is up now. */
    public void setHiveUp(HiveSide up) {
        hive.setUp(up);
        now.hiveUp = up;
    }
}
