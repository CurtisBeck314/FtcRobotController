package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Measured;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.SmallFile;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Shoots about 60 balls at different speeds, one at a time, while a phone films them. The robot stands still.
 * From the video and the log we learn how fast a ball leaves at each wheel speed.
 *
 * Run "1 Motor Check" and "2 Shooter Tuner" first. Safety glasses on. It shoots out over the INTAKE side.
 *
 *   Right bumper    hold it to pick up balls. It stops at four
 *   Left bumper     hold it to push them back out
 *   A               shoot
 *   B               stop everything
 *   D-pad up/down   fix how many balls are in it
 *
 * PART 1 finds the top speed for this room. Every A shoots ONE ball, 500 RPM faster than the last one.
 *   X      that was TOO HIGH. The top speed is the one before it. Goes to part 2
 *   START  that's fast enough. The top speed is this one. Goes to part 2
 *   Y      the same speed again
 *
 * PART 2 is 12 rounds of four balls, and 4 extra ones if there's time. Pick up four, press A, do it again. It never goes
 * faster than the top speed.
 *   Y             do the last round again
 *   X             skip this round
 *   D-pad left    make the top speed 100 RPM lower
 *   START         press it TWICE to go back to part 1. It keeps its place in the rounds
 *
 * The times between the balls are different in every round. That's how the video tracker knows which round it's looking at.
 * There are three kinds of rounds:
 *   single  one ball at a time
 *   feed    the same, but the transfer pushes some of them in slower. Does that change how fast they come out?
 *   burst   all four, as fast as in a match
 * On a PlayStation gamepad, A is cross, B is circle, X is square, Y is triangle and START is OPTIONS.
 * It remembers the top speed and the round for the rest of the day, also when somebody turns the robot off or puts new code on it.
 */
@TeleOp(name = "Shooter Study", group = "2 Tests")
public class ShooterStudy extends OpMode {
    enum Step { WAIT, SPIN_UP, BETWEEN, FEED, BURST }

    // Part 1
    private static final double FIRST_RPM = 1500;
    private static final double STEP_RPM = 500;
    private static final double LAST_RPM = 5000;

    // Part 2. What kind of round, and how fast in percent of the top speed
    private static final int SINGLE = 0;
    private static final int BURST = 1;
    private static final int FEED = 2;
    private static final String[] KINDS = {"single", "burst", "feed"};
    private static final int[][] ROUNDS = {
            {SINGLE, 90}, {SINGLE, 60}, {SINGLE, 100}, {SINGLE, 75}, {FEED, 90}, {BURST, 90},
            {SINGLE, 75}, {SINGLE, 100}, {SINGLE, 60}, {SINGLE, 90}, {BURST, 90}, {FEED, 90},
            {BURST, 75}, {FEED, 75}, {BURST, 90}, {FEED, 90}};      // these four are extra
    private static final int MAIN_ROUNDS = 12;
    /** In a feed round, every other ball gets pushed in with this power. */
    private static final double SLOW_FEED = 0.6;
    /** With the slow feed, a ball that isn't out by now might be stuck. Then turn it off and try again at full power. */
    private static final double SLOW_SECONDS = 0.6;
    /** Seconds between the balls of a round, from one feed to the next. No two rounds are alike. */
    private static final double[][] GAPS = {
            {2.5, 3.3, 5.0}, {2.5, 5.0, 3.3}, {3.3, 2.5, 5.0}, {3.3, 5.0, 2.5}, {3.3, 3.3, 4.1}, {3.3, 4.1, 3.3},
            {4.1, 2.5, 4.1}, {4.1, 3.3, 3.3}, {4.1, 4.1, 2.5}, {4.1, 5.0, 5.0}, {5.0, 2.5, 3.3}, {5.0, 3.3, 2.5}};

    private static final double STEADY_SECONDS = 0.7;       // hold the speed this long before the first ball
    private static final double LONGEST_SPIN_UP = 8;
    /** The transfer pushed this long and we felt nothing. Then the ball is probably out, and the counter missed it. */
    private static final double MISSED_SECONDS = 1.2;
    private static final double BURST_SECONDS = 3.5;

    // These stay when somebody presses STOP. The first four are in a file too, for when the robot gets turned off.
    private static final String FILE = "shooter-study.txt";
    private static final double SAME_DAY_HOURS = 14;
    private static double top;              // 0 until part 1 is done
    private static double highestAllowed;   // what somebody watched and said was fine
    private static int round;               // how many are done
    private static int ballsShot;
    private static final List<Double> bites = new ArrayList<>();    // what each ball took from the wheel, in RPM at AT_RPM

    private Robot robot;
    private Step step = Step.WAIT;
    private final ElapsedTime inStep = new ElapsedTime();
    private final ElapsedTime sinceNotReady = new ElapsedTime();
    private final ElapsedTime sinceFeed = new ElapsedTime();
    private double rpm;                     // for the shot or round we're doing now
    private double nextRpm = FIRST_RPM;     // part 1
    private double lastRpm;                 // part 1: the last speed we shot at. 0 if none
    private int loaded;                     // how many balls it had when this round started
    private int fed;                        // how many times we fed in this round
    private int out;                        // how many balls left in this round
    private double lostBefore;              // the wheel's lost speed just before this feed
    private boolean slow;                   // this ball gets pushed in slowly
    private double tryAgainAt;              // the slow push didn't work. Push at full power from then on
    private double pushedAt;                // when the transfer started to push, 0 if it hasn't yet
    private boolean again;
    private boolean startAlone;             // START is down, and nobody pressed A with it
    private final ElapsedTime sinceStart = new ElapsedTime(0);      // since START in part 2. Pressed twice means back to part 1
    private boolean guessed;                // for the note of one loop
    private String result = "";

    @Override
    public void init() {
        robot = new Robot(hardwareMap, "Shooter Study");
        remember();
        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Safety glasses on. It shoots out over the INTAKE side. Point that away from people. The turret stays where you put it. Press PLAY.");
        if (top > 0) telemetry.addData("It still knows", "top speed %.0f RPM, %d rounds done", top, round);
        robot.initTask(gamepad1, telemetry);
    }

    @Override
    public void start() {
        Robot.forgetPresses(gamepad1);
    }

    @Override
    public void loop() {
        robot.look();
        boolean a = gamepad1.aWasPressed() && !gamepad1.start;     // START + A is for connecting a gamepad
        boolean x = gamepad1.xWasPressed();
        boolean y = gamepad1.yWasPressed();
        // So START counts when you let go of it, and only if nobody pressed A with it.
        if (gamepad1.startWasPressed()) startAlone = true;
        if (gamepad1.a) startAlone = false;
        boolean start = gamepad1.startWasReleased() && startAlone;
        int change = (gamepad1.dpadUpWasPressed() ? 1 : 0) - (gamepad1.dpadDownWasPressed() ? 1 : 0);
        int faster = (gamepad1.dpadRightWasPressed() ? 100 : 0) - (gamepad1.dpadLeftWasPressed() ? 100 : 0);
        if (gamepad1.bWasPressed() && step != Step.WAIT) {
            result = "Stopped. A (cross) does it again.";
            goTo(Step.WAIT);
        }
        if (robot.didShoot()) {
            out++;
            ballsShot++;
        }

        robot.drivePowers(0, 0, 0);
        robot.askIntake(Intake.Ask.OFF);
        robot.setFeedSoon(false);
        robot.setFeedAnyway(false);
        robot.spin(step == Step.WAIT ? 0 : rpm);
        robot.transfer.setTestPower(step == Step.FEED && slow ? SLOW_FEED : 0);
        if (!robot.now.wheelReady) sinceNotReady.reset();

        switch (step) {
            case WAIT:
                robot.askIntake(gamepad1.left_bumper ? Intake.Ask.OUT : gamepad1.right_bumper ? Intake.Ask.IN : Intake.Ask.OFF);
                if (change != 0) robot.balls.setOnBoard(Math.min(4, robot.balls.getOnBoard() + change));
                if (top == 0) partOneButtons(x, y, start);
                else partTwoButtons(faster, x, y, start);
                if (a) begin();
                break;

            case SPIN_UP:
                if (isBurst()) robot.setFeedSoon(true);     // the same as in a match: the trigger is already open
                if (robot.shooter.getWheel().isEncoderDead()) {
                    result = "The shooter's encoder isn't moving, so nobody knows how fast the wheel is. Run 1 Motor Check and fix its wire.";
                    goTo(Step.WAIT);
                } else if (sinceNotReady.seconds() > STEADY_SECONDS) {
                    startFeed(isBurst() ? Step.BURST : Step.FEED);
                } else if (inStep.seconds() > LONGEST_SPIN_UP) {
                    result = String.format(Locale.US, "The wheel never held %.0f RPM. It got to %.0f. Run 2 Shooter Tuner, or it can't go that fast.%s",
                            rpm, robot.now.wheelRpm, top == 0 && lastRpm > 0 ? String.format(Locale.US, " START (OPTIONS) uses %.0f.", lastRpm) : "");
                    goTo(Step.WAIT);
                }
                break;

            case FEED:
                feedOne();
                break;

            case BETWEEN:
                // Both the trigger and the transfer are off here. A second ball that slipped out still gets counted.
                if (inStep.seconds() < 0.5) break;
                measureBite();
                // Feed four times even if it already counted four. One of them could have been noise, and then a ball is left.
                if (top == 0 || (robot.balls.getOnBoard() == 0 && fed >= loaded)) finish();
                else if (sinceFeed.seconds() > gap() && sinceNotReady.seconds() > 0.3) startFeed(Step.FEED);
                else if (sinceFeed.seconds() > gap() + LONGEST_SPIN_UP) {
                    result = "The wheel didn't get back up to speed. A (cross) does this round again.";
                    goTo(Step.WAIT);
                }
                break;

            case BURST:
                robot.setFeedAnyway(true);
                if (pushedAt == 0 && robot.isFeeding()) pushedAt = robot.now.time;
                if (inStep.seconds() > BURST_SECONDS || (robot.balls.getOnBoard() == 0 && inStep.seconds() > 1.5
                        && robot.now.time - robot.now.lastShotTime > 0.5)) finish();
                break;
        }
        robot.now.note = note();
        robot.act();
        show();
    }

    // ------------------------------------------------------------------ buttons between rounds

    private void partOneButtons(boolean tooHigh, boolean sameAgain, boolean fastEnough) {
        if (tooHigh && lastRpm > FIRST_RPM) startPartTwo(lastRpm - STEP_RPM);
        else if (tooHigh && lastRpm > 0) {
            nextRpm = FIRST_RPM;
            result = "Even the slowest one is too high, so there isn't enough room here.";
        } else if (fastEnough && lastRpm > 0) startPartTwo(lastRpm);
        else if ((tooHigh || fastEnough) && lastRpm == 0) result = "Shoot one first: A (cross).";
        else if (sameAgain && lastRpm > 0) nextRpm = lastRpm;
    }

    private void startPartTwo(double topRpm) {
        top = topRpm;
        highestAllowed = topRpm;
        if (round >= ROUNDS.length) round = 0;
        save();
        result = String.format(Locale.US, "The top speed is %.0f RPM. It won't go faster than that.%s", top, round > 0 ? " Going on with round " + (round + 1) + "." : "");
    }

    private void partTwoButtons(int faster, boolean skip, boolean lastRoundAgain, boolean backToPartOne) {
        // Up again only as far as somebody watched and said was fine.
        if (faster != 0) {
            top = Math.max(1000, Math.min(highestAllowed, top + faster));
            save();
        }
        if (skip && round < ROUNDS.length) {
            round++;
            again = false;
            save();
            result = "Skipped round " + round + ". Y (triangle) goes back to it.";
        }
        if (lastRoundAgain && round > 0 && !again) {
            round--;
            again = true;
            result = "";
        }
        if (backToPartOne && sinceStart.seconds() > 3) {
            sinceStart.reset();
            result = "Press START (OPTIONS) again to find the top speed again. Or just go on with A (cross).";
        } else if (backToPartOne) {
            top = 0;
            nextRpm = FIRST_RPM;
            lastRpm = 0;
            result = "Finding the top speed again, from the slowest.";
        }
    }

    /** Start over from part 1, as if the robot had just been turned on. */
    public static void forget() {
        top = 0;
        highestAllowed = 0;
        round = 0;
        ballsShot = 0;
        bites.clear();
        SmallFile.delete(FILE);
    }

    private static void save() {
        SmallFile.save(FILE, top, highestAllowed, round, ballsShot, System.currentTimeMillis());
    }

    /** What the file says, if the robot just got turned on and the file is from today. */
    private static void remember() {
        double[] saved = top > 0 ? null : SmallFile.load(FILE, 5);
        if (saved == null || Math.abs(System.currentTimeMillis() - saved[4]) > SAME_DAY_HOURS * 3600 * 1000) return;
        top = saved[0];
        highestAllowed = saved[1];
        round = (int) saved[2];
        ballsShot = (int) saved[3];
    }

    // ------------------------------------------------------------------ shooting

    private void begin() {
        if (top > 0 && round >= ROUNDS.length) {
            result = "All the rounds are done. Y (triangle) does the last one again.";
            return;
        }
        if (top > 0 && robot.balls.getOnBoard() == 0) {
            result = "It thinks it's empty. Pick up balls, or fix the number with D-pad up.";
            return;
        }
        rpm = top == 0 ? nextRpm : Math.min(top, Math.rint(top * percent() / 100.0));
        loaded = robot.balls.getOnBoard();
        fed = 0;
        out = 0;
        result = "";
        goTo(Step.SPIN_UP);
    }

    private void startFeed(Step how) {
        fed++;
        // Slow, full, slow, full. And the other way around in the next feed round.
        slow = top > 0 && ROUNDS[round][0] == FEED && (fed + kindBefore(FEED)) % 2 == 0;
        tryAgainAt = 0;
        pushedAt = 0;
        lostBefore = Double.NaN;
        sinceFeed.reset();
        goTo(how);
    }

    /**
     * How much speed did that ball take from the wheel? The shot counter needs to know. So "3 Count Shots" isn't needed
     * before this program. It uses the one in the middle, so a feed where two came out doesn't matter.
     */
    private void measureBite() {
        double bite = (lostBefore - robot.shooter.getWheel().getLostRpm()) * Settings.Counting.AT_RPM / rpm;
        lostBefore = Double.NaN;        // only once for every feed
        if (!(bite > 25 && bite < 1600)) return;
        bites.add(bite);
        List<Double> sorted = new ArrayList<>(bites);
        Collections.sort(sorted);
        // A bit too low is fine, too high misses balls.
        Measured.put("Counting.RPM_PER_BALL", Math.max(35, Math.rint(0.85 * sorted.get((sorted.size() - 1) / 2))));
    }

    /** Open the trigger, push, and close it again as soon as one ball is out. */
    private void feedOne() {
        // Never leave a motor at part power when it might be stuck. The hub stops answering then.
        if (slow && pushedAt > 0 && robot.now.time - pushedAt > SLOW_SECONDS && !robot.didShoot()) {
            slow = false;
            pushedAt = 0;
            tryAgainAt = robot.now.time + 0.2;
        }
        if (robot.now.time < tryAgainAt) {
            robot.setFeedSoon(true);        // the trigger stays open, the transfer is off
            return;
        }
        robot.setFeedAnyway(true);
        if (pushedAt == 0 && robot.isFeeding()) {
            pushedAt = robot.now.time;
            lostBefore = robot.shooter.getWheel().getLostRpm();
        }
        if (robot.didShoot()) {
            robot.setFeedAnyway(false);
            goTo(Step.BETWEEN);
        } else if (pushedAt > 0 && robot.now.time - pushedAt > MISSED_SECONDS) {
            robot.setFeedAnyway(false);
            if (robot.balls.getOnBoard() == 0) {        // so it's just empty
                finish();
                return;
            }
            // Give it a line in the log anyway, or the video would have a ball that the log doesn't.
            robot.addShotWeMissed(pushedAt);
            out++;
            ballsShot++;
            goTo(Step.BETWEEN);
            guessed = true;
            result = "Didn't feel ball " + out + " leave. If it did leave, that's fine, the video has it.";
        }
    }

    private void finish() {
        goTo(Step.WAIT);
        Measured.save();
        String shot = String.format(Locale.US, "%d ball%s at %.0f RPM. ", out, out == 1 ? "" : "s", rpm);
        if (top == 0) {
            lastRpm = rpm;
            nextRpm = Math.min(LAST_RPM, rpm + STEP_RPM);
            result = shot + "TOO HIGH? Press X (square). No ball came out? Press Y (triangle), then A (cross).";
            return;
        }
        round++;
        again = false;
        save();
        result = "Round " + round + " done: " + shot + (out == 4 ? "" : "Did it really shoot four? If not, Y (triangle) does it again. ") + result;
        robot.balls.setOnBoard(0);
    }

    private boolean isBurst() {
        return top > 0 && round < ROUNDS.length && ROUNDS[round][0] == BURST;
    }

    private int percent() {
        return ROUNDS[round][1];
    }

    /** How many rounds of this kind came before this one. */
    private static int kindBefore(int kind) {
        int count = 0;
        for (int i = 0; i < round; i++) if (ROUNDS[i][0] == kind) count++;
        return count;
    }

    /** Seconds from the last feed to the next one. */
    private double gap() {
        return GAPS[(round - kindBefore(BURST)) % GAPS.length][Math.min(2, Math.max(0, fed - 1))];
    }

    // ------------------------------------------------------------------ showing and saving

    /** This goes into the log, next to every ball. */
    private String note() {
        if (step == Step.WAIT) return "";
        // Like "r5 b2 90% feed t60 fed 123.45": round 5, ball 2, 90% of the top speed, a feed round, the transfer at 60% power, and
        // when it started to push. How long after that the ball comes out says how fast it went in.
        String text = top == 0 ? "part1 b1 single" : "r" + (round + 1) + " b" + Math.max(1, out + (guessed ? 0 : 1)) + " " + percent() + "% " + KINDS[ROUNDS[round][0]];
        text += slow ? " t60" : " t100";
        if (pushedAt > 0) text += String.format(Locale.US, " fed %.3f", pushedAt);
        if (again) text += " again";
        if (guessed) text += " guessed";
        guessed = false;
        return text;
    }

    private void goTo(Step next) {
        step = next;
        inStep.reset();
        if (next == Step.SPIN_UP) sinceNotReady.reset();
    }

    private void show() {
        if (step != Step.WAIT) {
            telemetry.addLine(step + "   B (circle) = stop");
        } else if (top == 0) {
            telemetry.addLine("PART 1: find the top speed. Watch how high each ball goes.");
            telemetry.addData("A (cross) = shoot ONE ball at", "%.0f RPM", nextRpm);
            if (lastRpm > 0) telemetry.addData("The last one was", "%.0f RPM.  X (square) = TOO HIGH.  START (OPTIONS) = fast enough.  Y (triangle) = the same again", lastRpm);
        } else if (round < ROUNDS.length) {
            if (round >= MAIN_ROUNDS) telemetry.addLine("THE 12 MAIN ROUNDS ARE DONE. The rest are extra.");
            telemetry.addData("PART 2, next round", "%d of %d, %.0f RPM, %s.  A (cross) = shoot", round + 1,
                    round < MAIN_ROUNDS ? MAIN_ROUNDS : ROUNDS.length, top * percent() / 100, KINDS[ROUNDS[round][0]]);
            telemetry.addData("Top speed", "%.0f RPM.  D-pad left = lower.  START (OPTIONS) twice = find it again", top);
            telemetry.addLine("Y (triangle) = the last round again.  X (square) = skip this round");
        } else telemetry.addLine("ALL 16 ROUNDS DONE. Press STOP.");
        if (!result.isEmpty()) telemetry.addLine(result);
        telemetry.addData("BALLS IN IT", "%d.  Right bumper picks up, left pushes out, D-pad up/down fixes it", robot.balls.getOnBoard());
        telemetry.addData("Balls shot", "%d. One ball slows the wheel by about %.0f RPM", ballsShot, Settings.Counting.RPM_PER_BALL / 0.85);
        telemetry.addData("Wheel", "%.0f of %.0f RPM", robot.now.wheelRpm, robot.now.wheelTargetRpm);
        robot.showWarnings(telemetry);
    }

    @Override
    public void stop() {
        if (robot != null) robot.stop();
    }
}
