package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Measured;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.SmallFile;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Finds out what it takes to get all four balls out of the shooter. It does everything by itself. Press INIT and PLAY once, and
 * then just roll balls at it.
 *
 * THE INTAKE SIDE IS THE SIDE IT SHOOTS OVER. Safety glasses on, stand to the side, and roll the balls in from far away.
 *
 * Every round:
 *   1. The wheel is off. It says "Ready for balls" and picks up until it has four.
 *   2. It says "Shooting in three seconds" and counts down. Then the wheel spins up and the trigger opens. The trigger stays open,
 *      because a ball needs the other balls behind it to get pushed across the gaps between the rollers.
 *   3. It feeds in the way of this round (see ROUNDS). A dip in the wheel's speed means a ball went out.
 *   4. Some left? It backs up a little and pushes again, and every time that fails it backs up more (see BACK_UPS).
 *   5. It closes the trigger and runs the transfer for a moment. If that gets stuck there's still a ball in it.
 *   6. It pushes everything out the front, turns everything off for five seconds, and starts over.
 *
 * It picks the later rounds itself, from what worked best. When it's done, the intake goes forward, back, forward, back at half
 * speed and turns off.
 *
 * Circle (B) stops everything, and Cross (A) carries on after that. STOP works too, any time.
 *
 * The intake and the transfer only ever run at full power here, or not at all. The Expansion Hub stops answering when a motor is
 * stuck at part power. (Only the signal at the very end is half power, and then it's empty.)
 *
 * It writes feed-....csv next to the measured numbers: one line for every push. The normal log has every loop.
 */
@TeleOp(name = "Feed Study", group = "2 Tests")
public class FeedStudy extends OpMode {
    enum Step { PICK_UP, UNJAM, COUNT_DOWN, SPIN_UP, OPEN, BACK, REST, PUSH, WATCH, CHECK, OUT, PAUSE, SIGNAL, DONE, STOPPED }

    // The ways to feed
    static final int HER_WAY = 0;       // both motors on for four seconds, whatever happens
    private static final int TRANSFER_ONLY = 1; // the same without the intake, and then with it
    private static final int ONE_AT_A_TIME = 2; // both on until a ball is out, then stop. And again
    private static final int BACK_UP_FIRST = 3; // the same, but it backs up a little before every push
    private static final int THROW_LAST_TWO = 4;    // one at a time, and it only backs up for the last two
    static final int FAST = 5;          // both on until no more come out, then back up and push for the rest
    private static final int WINNER = 6;        // whatever got the most out of the one-at-a-time ways
    private static final String[] WAYS = {"full push", "transfer only", "one at a time", "back up first", "throw last two", "fast", "winner"};

    /** The rounds: how to feed, and the wheel's speed. The first four answer the most, so it's fine to stop after those. */
    private static final int[][] ROUNDS = {
            {HER_WAY, 3000}, {TRANSFER_ONLY, 3000}, {ONE_AT_A_TIME, 3000}, {BACK_UP_FIRST, 3000},
            {THROW_LAST_TWO, 3000}, {FAST, 3000}, {HER_WAY, 2500}, {THROW_LAST_TWO, 3000},
            {WINNER, 2500}, {WINNER, 2000}, {FAST, 2500}};

    /**
     * For a ball that won't go: how long the transfer backs up, how long the intake does, and how long to rest before pushing
     * again. In seconds. The intake is about ten times faster than the transfer, so a little of it goes a long way.
     */
    private static final double[][] BACK_UPS = {{0.10, 0, 0}, {0.20, 0, 0}, {0.35, 0, 0}, {0.35, 0, 0.30}, {0.35, 0.10, 0}, {0.60, 0.20, 0}};
    private static final double FIRST_BACK_UP = 0.15;       // for the BACK_UP_FIRST way

    /** We notice a dip about this long after the ball touched the wheel. */
    private static final double DIP_LATE = 0.06;

    private static final double LONG_PUSH = 4.0;
    private static final double SHORT_PUSH = 1.5;           // give up on a ball after this
    private static final double HELP_PUSH = 1.0;            // the same, after backing up (plus the time it backed up)
    private static final double WATCH_SECONDS = 0.8;        // after a push, to see if another one slips out
    private static final double PAUSE_SECONDS = 5;
    private static final double OUT_SECONDS = 1.5;
    /** Under this many volts with everything off, stop. A tired battery would change the results. */
    private static final double LOWEST_VOLTS = 11.8;

    private final String name;
    private final int[][] rounds;
    private final String roundFile;         // it remembers which round is next in here, or null

    private Robot robot;
    private final DipFinder dips = new DipFinder();
    private Step step = Step.PICK_UP;
    private final ElapsedTime inStep = new ElapsedTime();
    private final ElapsedTime sinceNotReady = new ElapsedTime();

    // Picking up
    private int countBefore;
    private double gotThreeAt;
    private final ElapsedTime sinceFull = new ElapsedTime();
    private int jams;

    // This round
    private int round;                      // 0 is the first one
    private int way;
    private int loaded = 4;
    private int out;                        // how many dips
    private int pushes;
    private int outAlone;                   // how many came out before it had to back up more and more
    private boolean onLadder;
    private int checks;                     // how often it had to go on after CHECK found one more
    private int rung;                       // which one of BACK_UPS
    private double roundStart;

    // This push
    private double back;
    private double backIntake;
    private double rest;
    private double longest;
    private boolean withIntake;
    private boolean stopAtDip;
    private double pushedAt;
    private double stoppedAt;
    private double lastDipAt;
    private double firstDipAfter;
    private int outThisPush;
    private int outAfterStop;
    private double biggestDip;
    private double dipSeconds;
    private double wheelBefore;
    private double voltsBefore;
    private double lowestVolts;
    private double mostIntakeAmps;
    private double mostTransferAmps;

    // All the rounds
    private final int[] rungWorked = new int[BACK_UPS.length];
    private final int[] rungFailed = new int[BACK_UPS.length];
    private final int[] failedNow = new int[BACK_UPS.length];       // in this round
    private final double[] score = new double[WAYS.length];
    private final List<Double> sizes = new ArrayList<>();   // of the dips, as if the wheel was at 3000 RPM
    private int roundsWithNothing;
    private boolean leftSomething;
    private boolean finishing;
    private boolean cancelled;              // somebody stopped this round, so it doesn't count
    private String result = "";
    private String before = "";
    private String why = "";
    private BufferedWriter file;

    public FeedStudy() {
        this("Feed Study", ROUNDS, null);
    }

    /** Another program with the same steps and different rounds, like "Burst Study". */
    FeedStudy(String name, int[][] rounds, String roundFile) {
        this.name = name;
        this.rounds = rounds;
        this.roundFile = roundFile;
    }

    @Override
    public void init() {
        robot = new Robot(hardwareMap, name);
        robot.turret.leaveAlone();
        double[] saved = roundFile == null ? null : SmallFile.load(roundFile, 2);
        if (saved != null && saved[0] < rounds.length && Math.abs(System.currentTimeMillis() - saved[1]) < 14 * 3600e3) round = (int) saved[0];
        robot.balls.setOnBoard(0);
        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("It does everything BY ITSELF after PLAY: picks up four, counts down, SHOOTS OVER THE INTAKE, and does it again.");
        telemetry.addLine("Safety glasses on. Point the intake away from people. Roll the balls in from far away, from the side.");
        telemetry.addLine("Nothing in the robot, nobody near it? Press PLAY.");
        if (gamepad1.yWasPressed()) round = 0;
        if (round > 0) telemetry.addLine("It goes on with round " + (round + 1) + ". Triangle (Y) = start over with round 1.");
        robot.initTask(gamepad1, telemetry);
    }

    @Override
    public void start() {
        Robot.forgetPresses(gamepad1);
        Robot.forgetPresses(gamepad2);
        try {
            File folder = Measured.file.getParentFile();
            folder.mkdirs();
            file = new BufferedWriter(new FileWriter(new File(folder, "feed-" + System.currentTimeMillis() / 1000 + ".csv")));
        } catch (IOException e) {
            file = null;        // it works without it
        }
        write("# " + name);
        write("round,way,rpm,push,balls_out_before,back_s,back_intake_s,rest_s,rung,intake,pushed_at,first_dip_after,out_in_push,out_after_stop,"
                + "dip_rpm,dip_s,push_s,wheel_before,volts_before,volts_low,intake_amps,transfer_amps");
        robot.balls.setOnBoard(0);
        startRound();
    }

    // ------------------------------------------------------------------ every loop

    @Override
    public void loop() {
        robot.look();
        boolean a = gamepad1.aWasPressed() && !gamepad1.start;     // START + A is for connecting a gamepad
        if (Robot.circleWasPressed(this) && step != Step.DONE) {
            why = "Stopped. Cross (A) pushes the balls out and does this round again.";
            cancelled = true;
            goTo(Step.STOPPED);
        }
        robot.drivePowers(0, 0, 0);
        // (Also while it checks if it's empty. A late ball gets stuck in a wheel that's stopping.)
        boolean spinning = step == Step.SPIN_UP || step == Step.OPEN || isFeeding() || step == Step.CHECK;
        robot.spin(spinning ? rpm() : 0);
        if (!robot.now.wheelReady) sinceNotReady.reset();
        if (spinning && robot.shooter.getWheel().isEncoderDead()) finish("The shooter's encoder isn't moving, so it can't feel the balls go out. Check its wire.");
        watchTheWheel();

        switch (step) {
            case PICK_UP:
                pickUp();
                break;
            case UNJAM:
                robot.runByHand(-1, 0, false);
                if (inStep.seconds() > 0.2) {
                    robot.balls.setOnBoard(countBefore);
                    goTo(Step.PICK_UP);
                }
                break;
            case COUNT_DOWN:
                robot.runByHand(0, 0, false);
                if (inStep.seconds() > 3) goTo(Step.SPIN_UP);
                break;
            case SPIN_UP:
                robot.runByHand(0, 0, false);
                // The wheel still settles for a moment after it gets there, and that looks a bit like a ball.
                if (sinceNotReady.seconds() > 2.5 || (inStep.seconds() > 7 && robot.now.wheelRpm > 0.8 * rpm())) goTo(Step.OPEN);
                else if (inStep.seconds() > 9) finish(String.format(Locale.US, "The wheel only got to %.0f RPM. Run 2 Shooter Tuner.", robot.now.wheelRpm));
                break;
            case OPEN:
                robot.runByHand(0, 0, true);
                if (inStep.seconds() > Settings.Trigger.SECONDS) nextPush();
                break;
            case BACK:
                robot.runByHand(inStep.seconds() < backIntake ? -1 : 0, -1, true);
                if (inStep.seconds() >= back) goTo(rest > 0 ? Step.REST : Step.PUSH);
                break;
            case REST:
                robot.runByHand(0, 0, true);
                if (inStep.seconds() >= rest) goTo(Step.PUSH);
                break;
            case PUSH:
                robot.runByHand(withIntake ? 1 : 0, 1, true);
                push();
                break;
            case WATCH:
                robot.runByHand(0, 0, true);
                if (!dips.inDip() && inStep.seconds() > (way == FAST || (onLadder && outThisPush == 0) ? 0.3 : WATCH_SECONDS)) {
                    writePush();
                    nextPush();
                }
                break;
            case CHECK:
                checkIfEmpty();
                break;
            case OUT:
                robot.runByHand(-1, -1, false);
                if (inStep.seconds() > OUT_SECONDS) endRound();
                break;
            case PAUSE:
                robot.runByHand(0, 0, false);
                if (inStep.seconds() > PAUSE_SECONDS) afterPause();
                break;
            case SIGNAL:
                int part = (int) (inStep.seconds() / 0.7);
                robot.runByHand(part >= 4 ? 0 : part % 2 == 0 ? 0.5 : -0.5, 0, false);
                if (part >= 4) goTo(Step.DONE);
                break;
            case STOPPED:
                robot.runByHand(0, 0, false);
                if (a) goTo(Step.OUT);
                break;
            case DONE:
                robot.runByHand(0, 0, false);
                break;
        }
        robot.now.note = note();
        robot.act();
        show();
    }

    private boolean isFeeding() {
        return step == Step.BACK || step == Step.REST || step == Step.PUSH || step == Step.WATCH;
    }

    // ------------------------------------------------------------------ picking up

    private void pickUp() {
        robot.stopByHand();
        // Twelve seconds on, three off, so the motor doesn't get hot when nobody rolls any balls.
        boolean resting = inStep.seconds() % 15 > 12;
        robot.askIntake(resting ? Intake.Ask.OFF : Intake.Ask.IN);
        int count = robot.balls.getOnBoard();
        if (count < 3) {
            countBefore = count;
            gotThreeAt = inStep.seconds();
        }
        if (!robot.balls.isFull()) sinceFull.reset();
        // The intake stops by itself, once ball four is all the way in.
        if (!robot.balls.isFull() || (robot.intake.getState() != Intake.State.OFF && sinceFull.seconds() < 0.5)) return;
        // Two balls side by side get stuck in the intake, and that feels like four. The count then jumps from one or two
        // straight to four. So let go of them and try again.
        if (inStep.seconds() - sinceFull.seconds() - gotThreeAt < 0.35 && jams < 3) {
            jams++;
            goTo(Step.UNJAM);
            return;
        }
        loaded = robot.balls.getOnBoard();
        // It says the speed too, so it's on every video.
        say(String.format(Locale.US, "%.0f. Shooting in three seconds. Stand clear.", rpm()));
        goTo(Step.COUNT_DOWN);
    }

    // ------------------------------------------------------------------ feeding

    /** Decide what to do now: push again, back up more, or stop because they're all out. */
    private void nextPush() {
        boolean worked = pushes > 0 && outThisPush > 0;
        if (pushes > 0 && onLadder && rung >= 0) {
            if (worked) rungWorked[rung]++;
            else {
                rungFailed[rung]++;
                failedNow[rung]++;
                rung++;
            }
        }
        // (All of them could also be out because they rolled out while the trigger opened.)
        if (out >= loaded) {
            goTo(Step.CHECK);
            return;
        }
        if (!onLadder) {
            switch (way) {
                case HER_WAY:
                    if (pushes == 0) startPush(0, 0, LONG_PUSH, true, false);
                    else climb(0);
                    return;
                case TRANSFER_ONLY:
                    if (pushes == 0) startPush(0, 0, LONG_PUSH, false, false);
                    else if (pushes == 1) startPush(0, 0, SHORT_PUSH, true, false);
                    else climb(0);
                    return;
                case BACK_UP_FIRST:
                    if (pushes == 0 || worked) startPush(FIRST_BACK_UP, 0, SHORT_PUSH, true, true);
                    else climb(1);
                    return;
                case THROW_LAST_TWO:
                    if (out < loaded - 2 && (pushes == 0 || worked)) startPush(0, 0, SHORT_PUSH, true, true);
                    else climb(bestRung());
                    return;
                case FAST:
                    if (pushes == 0) startPush(0, 0, LONG_PUSH, true, false);
                    else climb(bestRung());
                    return;
                default:
                    if (pushes == 0 || worked) startPush(0, 0, SHORT_PUSH, true, true);
                    else climb(0);
                    return;
            }
        }
        climb(rung);
    }

    /** Back up and push, and every time that fails, back up more. */
    private void climb(int from) {
        if (!onLadder) outAlone = out;
        onLadder = true;
        rung = from;
        if (rung >= BACK_UPS.length) goTo(Step.CHECK);
        else {
            startPush(BACK_UPS[rung][0], BACK_UPS[rung][2], HELP_PUSH + BACK_UPS[rung][0], true, true);
            backIntake = BACK_UPS[rung][1];
        }
    }

    /** The shortest one that worked at least as often as it failed. */
    private int bestRung() {
        for (int i = 0; i < BACK_UPS.length; i++) if (rungWorked[i] > 0 && rungWorked[i] >= rungFailed[i]) return i;
        return 0;
    }

    private void startPush(double back, double rest, double longest, boolean withIntake, boolean stopAtDip) {
        this.back = back;
        backIntake = 0;
        this.rest = rest;
        this.longest = longest;
        this.withIntake = withIntake;
        this.stopAtDip = stopAtDip;
        pushes++;
        outThisPush = 0;
        outAfterStop = 0;
        biggestDip = 0;
        dipSeconds = 0;
        firstDipAfter = Double.NaN;
        lastDipAt = Double.NaN;
        pushedAt = stoppedAt = Double.NaN;
        lowestVolts = 99;
        mostIntakeAmps = mostTransferAmps = 0;
        wheelBefore = robot.now.wheelRpm;
        voltsBefore = robot.now.batteryVolts;
        goTo(back > 0 ? Step.BACK : Step.PUSH);
    }

    private void push() {
        if (Double.isNaN(pushedAt)) pushedAt = robot.now.time;
        double pushing = robot.now.time - pushedAt;
        if (pushing > 0.15) {       // before that it's only the motors starting
            mostIntakeAmps = Math.max(mostIntakeAmps, robot.now.intakeAmps);
            mostTransferAmps = Math.max(mostTransferAmps, robot.now.transferAmps);
        }
        lowestVolts = Math.min(lowestVolts, robot.now.batteryVolts);
        // The fast way keeps going until no ball came out for a while.
        double sinceDip = robot.now.time - (Double.isNaN(lastDipAt) ? pushedAt + 0.6 : lastDipAt);
        boolean noMore = way == FAST && !onLadder && sinceDip > 0.6;
        if (pushing > longest || (stopAtDip && outThisPush > 0) || noMore) {
            stoppedAt = robot.now.time;
            goTo(Step.WATCH);
        }
    }

    /** Every dip is a ball. */
    private void watchTheWheel() {
        boolean watching = step == Step.OPEN || isFeeding();
        boolean settled = (step != Step.PUSH && step != Step.BACK) || inStep.seconds() > 0.08;
        boolean dip = dips.update(robot.now.time, robot.getDt(), robot.shooter.getWheel().getLostRpm(), watching, settled);
        if (dip) {
            out++;
            lastDipAt = robot.now.time;
            robot.addShotWeMissed(robot.now.time - DIP_LATE);      // so the log gets a line for it
            if (step == Step.PUSH) {
                outThisPush++;
                if (Double.isNaN(firstDipAfter)) firstDipAfter = robot.now.time - pushedAt;
            }
            if (step == Step.WATCH) {
                outAfterStop++;
                outThisPush++;
            }
        }
        if (dips.justEnded()) {
            // A ball takes more speed from a faster wheel, so compare them as if they were all at 3000 RPM.
            double size = dips.getSize() * 3000 / rpm();
            // Balls right behind each other make one long dip. (The first one is counted already.) On the real robot one ball's dip was over
            // in 0.14 seconds, and the ones with more balls took 0.17 or longer.
            int more = dips.getSeconds() < 0.15 ? 0 : Math.min(loaded - out, (int) Math.round(size / Settings.Counting.RPM_PER_BALL) - 1);
            for (int i = 0; i < more; i++) {
                out++;
                outThisPush++;
                if (step == Step.WATCH) outAfterStop++;
                robot.addShotWeMissed(robot.now.time - dips.getSeconds());
            }
            if (more <= 0) sizes.add(size);
            if (dips.getSize() > biggestDip) {
                biggestDip = dips.getSize();
                dipSeconds = dips.getSeconds();
            }
        }
    }

    /** With the trigger closed, a ball stops the transfer. If it keeps turning, it's empty. */
    private void checkIfEmpty() {
        int power = inStep.seconds() < Settings.Trigger.SECONDS ? 0 : 1;
        boolean stuck = robot.transfer.hasBallAtTrigger();
        robot.runByHand(power, power, false);
        if (!stuck && inStep.seconds() < Settings.Trigger.SECONDS + 1) return;
        leftSomething = stuck;
        if (!stuck) {
            // Nothing there. So backing up didn't fail, there just was no ball any more.
            for (int i = 0; i < BACK_UPS.length; i++) rungFailed[i] -= failedNow[i];
            Arrays.fill(failedNow, 0);
        }
        if (stuck && out >= loaded) {
            // It felt one more than really went out. So there's still a ball in it. Shoot that one too.
            out = loaded - 1;
            onLadder = false;
            if (checks++ < 2) {
                goTo(Step.SPIN_UP);
                return;
            }
        }
        goTo(Step.OUT);
    }

    // ------------------------------------------------------------------ rounds

    private void startRound() {
        out = 0;
        pushes = 0;
        outAlone = -1;
        onLadder = false;
        rung = -1;
        jams = 0;
        checks = 0;
        Arrays.fill(failedNow, 0);
        cancelled = false;
        leftSomething = false;
        way = rounds[round][0];
        if (way == WINNER) way = winner();
        robot.balls.setOnBoard(0);
        say(round == 0 ? "Ready for balls." : "Ready for four more balls.");
        goTo(Step.PICK_UP);
    }

    private void endRound() {
        robot.balls.setOnBoard(0);
        if (pushes > 0 && !cancelled) {
            if (outAlone < 0) outAlone = out;
            // Most balls out without extra help wins. Then fewest that slipped out behind another one.
            score[way] = outAlone + 0.1 * Math.min(out, 4);
            roundsWithNothing = out == 0 ? roundsWithNothing + 1 : 0;
            if (!sizes.isEmpty()) dips.setLine(Math.min(200, 0.35 * middle(sizes)));
            String line = String.format(Locale.US, "Round %d, %s at %.0f RPM: %d of %d out, %d of them without backing up more. After that %s.",
                    round + 1, WAYS[way], rpm(), out, loaded, outAlone, leftSomething ? "a ball was still stuck in it" : "nothing was at the trigger any more");
            result = line + "\n" + before;
            before = line;
            RobotLog.ii("FeedStudy", line);
            write("# " + line);
            if (!(round == 0 && out == 0)) round++;        // nothing at all in the first round? Do that one again
            if (roundFile != null) SmallFile.save(roundFile, round, System.currentTimeMillis());
            save();
        }
        if (!finishing) say("Stay back. I am still running.");
        goTo(finishing ? Step.SIGNAL : Step.PAUSE);
    }

    private void afterPause() {
        if (roundsWithNothing >= 2) finish("Nothing came out two rounds in a row, so there's no point in going on.");
        else if (round >= rounds.length) finish("All " + rounds.length + " rounds are done.");
        else if (robot.now.batteryVolts < LOWEST_VOLTS) finish(String.format(Locale.US, "The battery is down to %.1f volts. Put in a full one to do more.", robot.now.batteryVolts));
        else startRound();
    }

    private int winner() {
        int best = ONE_AT_A_TIME;
        if (score[BACK_UP_FIRST] > score[best]) best = BACK_UP_FIRST;
        if (score[THROW_LAST_TWO] > score[best]) best = THROW_LAST_TWO;
        // None of them got three out without help? Then don't.
        return score[best] < 3 ? FAST : best;
    }

    private void finish(String reason) {
        if (finishing) return;
        finishing = true;
        why = reason;
        write("# " + reason + " " + describeBest());
        RobotLog.ii("FeedStudy", reason + " " + describeBest());
        save();
        say(name + " is done.");
        goTo(step == Step.PAUSE ? Step.SIGNAL : Step.OUT);      // the signal is at half power, so it has to be empty first
    }

    /** For the programs that shoot: how long to back up for the last balls, and how big a dip is. */
    private void save() {
        int best = bestRung();
        SmallFile.save("feed-study.txt", rungWorked[best] > 0 ? BACK_UPS[best][0] : -1, BACK_UPS[best][1], BACK_UPS[best][2], sizes.isEmpty() ? 0 : middle(sizes), round);
    }

    private String describeBest() {
        StringBuilder text = new StringBuilder();
        for (int i = 0; i < BACK_UPS.length; i++) {
            if (rungWorked[i] + rungFailed[i] == 0) continue;
            text.append(String.format(Locale.US, "Back %.2f s%s%s: %d of %d. ", BACK_UPS[i][0], BACK_UPS[i][1] > 0 ? " with intake" : "", BACK_UPS[i][2] > 0 ? " and rest" : "",
                    rungWorked[i], rungWorked[i] + rungFailed[i]));
        }
        if (!sizes.isEmpty()) text.append(String.format(Locale.US, "One ball takes about %.0f RPM at 3000.", middle(sizes)));
        return text.toString();
    }

    private static double middle(List<Double> numbers) {
        List<Double> sorted = new ArrayList<>(numbers);
        Collections.sort(sorted);
        return sorted.get(sorted.size() / 2);
    }

    // ------------------------------------------------------------------ showing and saving

    private double rpm() {
        return rounds[Math.min(round, rounds.length - 1)][1];
    }

    private void goTo(Step next) {
        step = next;
        inStep.reset();
        if (next == Step.SPIN_UP) sinceNotReady.reset();
    }

    private void say(String words) {
        telemetry.speak(words);
    }

    /** This goes into the log next to every loop. */
    private String note() {
        if (step == Step.PICK_UP || step == Step.DONE || step == Step.STOPPED) return step.toString();
        String text = String.format(Locale.US, "r%d %s %s", round + 1, WAYS[way], step);
        if (!isFeeding()) return text;
        return text + String.format(Locale.US, " push %d out %d back %.2f rest %.2f rung %d", pushes, out, back, rest, onLadder ? rung + 1 : 0)
                + (Double.isNaN(pushedAt) ? "" : String.format(Locale.US, " pushed %.3f", pushedAt));
    }

    private void writePush() {
        write(String.format(Locale.US, "%d,%s,%.0f,%d,%d,%.2f,%.2f,%.2f,%d,%d,%.3f,%.3f,%d,%d,%.0f,%.3f,%.3f,%.0f,%.2f,%.2f,%.1f,%.1f",
                round + 1, WAYS[way], rpm(), pushes, out - outThisPush, back, backIntake, rest, onLadder ? rung + 1 : 0, withIntake ? 1 : 0, pushedAt, firstDipAfter,
                outThisPush, outAfterStop, biggestDip, dipSeconds, stoppedAt - pushedAt, wheelBefore, voltsBefore, lowestVolts, mostIntakeAmps, mostTransferAmps));
    }

    private void write(String line) {
        if (file == null) return;
        try {
            file.write(line + "\n");
            file.flush();       // so nothing is lost when somebody turns the robot off
        } catch (IOException e) {
            file = null;
        }
    }

    private void show() {
        switch (step) {
            case PICK_UP:
            case UNJAM:
                telemetry.addLine("ROLL FOUR BALLS AT IT, from far away. The wheel is off.");
                telemetry.addData("Balls in it", robot.balls.getOnBoard());
                break;
            case COUNT_DOWN:
                telemetry.addLine("SHOOTING OVER THE INTAKE IN " + (int) Math.ceil(3 - inStep.seconds()) + "   STAND CLEAR");
                break;
            case PAUSE:
                telemetry.addLine("Everything is off. It picks up again in a moment.");
                break;
            case SIGNAL:
            case DONE:
                telemetry.addLine("DONE. " + why);
                telemetry.addLine(describeBest());
                break;
            case STOPPED:
                telemetry.addLine(why);
                break;
            default:
                telemetry.addLine("SHOOTING. STAND CLEAR.   " + step);
                break;
        }
        telemetry.addLine("Circle (B) = stop everything.");
        telemetry.addData("Round", "%d of %d, %s, %.0f RPM. Out so far: %d", Math.min(round + 1, rounds.length), rounds.length, WAYS[way], rpm(), out);
        telemetry.addData("Wheel", "%.0f RPM. A dip is more than %.0f", robot.now.wheelRpm, dips.getLine());
        if (!result.isEmpty()) telemetry.addLine(result);
        robot.showWarnings(telemetry);
    }

    @Override
    public void stop() {
        if (robot != null) robot.stop();
        if (file != null) {
            try {
                file.close();
            } catch (IOException e) {
                // nothing to do about it
            }
            file = null;
        }
    }
}
