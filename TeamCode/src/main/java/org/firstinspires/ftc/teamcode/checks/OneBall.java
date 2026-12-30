package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Measured;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.ShotCounter;
import org.firstinspires.ftc.teamcode.robot.SmallFile;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

/**
 * One tap, one ball. Three programs use this: "One Ball" (with buttons), "One Ball Tuner" and "Film Shots" (both all by themselves).
 *
 * How it lets only one ball through:
 *   1. SEAT (reload): the trigger is closed. Only the transfer runs, and the intake gives the balls short pushes, until a ball is at the
 *      trigger. Then everything stops right away. With the intake and the transfer both at full power, the balls went right through
 *      the closed trigger on the real robot.
 *   2. OPEN: the trigger opens. That takes a moment (Settings.Trigger.SECONDS), and nothing else moves.
 *   3. PUSH: ONLY the transfer runs, until the wheel feels a ball. The intake stays off. On the real robot that was exactly one ball,
 *      every time.
 *   4. FREE: the transfer turns backward right away and pulls the next ball out of the trigger's way. Only then the trigger closes.
 *   5. LOOK: it adds up how much speed the wheel lost. One ball, or two? Then it starts over with SEAT.
 * Nothing went out? Then it pulls back, reloads, and tries again.
 *
 * THE LAST BALL is different. Nothing pushes it from behind, so it stops in a gap between the rollers, and it rolls back down while
 * it waits. But nothing can come along with it either. So it doesn't reload. When you tap, the trigger opens, the ball backs up
 * a little, and then the intake and the transfer both throw it.
 *
 * What it learns is saved on the robot in one-ball.txt: if two balls ever come out of one push, that push gets shorter. If one ever
 * gets through the closed trigger, the intake pushes shorter when it reloads.
 *
 * IT SHOOTS OVER THE INTAKE. The wheel only starts after a spoken warning and three seconds.
 * The intake and the transfer only ever run at full power or not at all (a stuck motor at part power freezes the Expansion Hub).
 *
 * It writes feed-one-....csv next to the measured numbers: one line for every ball. The normal log has every loop, with the trigger.
 */
abstract class OneBall extends OpMode {
    enum Step { IDLE, PICK_UP, UNJAM, FREE, COUNT_DOWN, SPIN_UP, SEAT, READY, OPEN, BACK, PUSH, LOOK, CLOSE, ALL, CLEAR, OUT, PAUSE, SIGNAL, DONE, STOPPED }

    private static final String FILE = "one-ball.txt";
    /** The speed we learned everything at. */
    private static final double NORMAL_RPM = 3000;
    /** The transfer never pushes longer than this without a ball. */
    private static final double LONGEST_PUSH = 0.6;
    /** After a ball, the transfer pulls back this long. The first 0.1 seconds only stop it. With an encoder it knows how far. */
    private static final double PULL_BACK = 0.22;
    private static final int TRIES = 4;
    /** Reloading: first the transfer alone for this long, and again after every push from the intake. */
    private static final double SEAT_ALONE = 0.2;
    /** How long the intake pushes, a little longer every time. */
    private static final double[] SEAT_PUSHES = {0.10, 0.10, 0.13, 0.16};
    /** If no ball gets there, both back up this long and it starts over. */
    private static final double[] SEAT_BACK = {0, 0.15, 0.30};
    /** A ball that waited longer than this at the trigger may have rolled back. So it reloads once more before it opens. */
    private static final double STILL_THERE = 1.0;
    private static final double OUT_SECONDS = 1.5;
    private static final double ALL_OUT_SECONDS = 5;        // when there may be more than one in it
    private static final double LOWEST_VOLTS = 11.8;
    /** In the first real run ball one got to the trigger 0.26 to 0.34 seconds after it was counted. */
    private static final double REACHES_TRIGGER = 1.0;
    private static final String NOT_HOLDING = "THE TRIGGER DIDN'T HOLD THE BALL. Everything is off. Look at its arm, its screw and its wire.";

    private final String name;
    private final boolean byItself;
    protected Robot robot;
    /** The wheel's speed. "Film Shots" changes it every round. */
    protected double rpm = NORMAL_RPM;
    private final BallFeeler feeler = new BallFeeler();
    private final ShotCounter counter = new ShotCounter();      // for when they all come out right behind each other
    private Step step = Step.IDLE;
    private Step afterFree = Step.SEAT;
    private final ElapsedTime inStep = new ElapsedTime();
    private final ElapsedTime sinceNotReady = new ElapsedTime();
    private final ElapsedTime sinceGhost = new ElapsedTime();       // since it felt a ball that can't be there
    private final ElapsedTime wheelStuck = new ElapsedTime();
    private final ElapsedTime wheelStill = new ElapsedTime();
    private boolean triggerOpen;

    // What it learned, for ball 1 to 4
    private final double[] longest = {LONGEST_PUSH, LONGEST_PUSH, LONGEST_PUSH, LONGEST_PUSH};
    private final double[] good = {0, 0, 0, 0};         // how many times in a row exactly one came out
    private double gentle = 1;                          // how much of SEAT_PUSHES the intake really does

    // Picking up
    private int countBefore;
    private double gotThreeAt;
    private double firstBallAt = Double.NaN;
    private boolean closedAgain;
    private final ElapsedTime sinceFull = new ElapsedTime();
    private int jams;

    // This load of balls
    protected int round;            // 0 is the first one
    private int loaded;
    private int left;               // how many are still in it, as far as we know
    private boolean unsure;         // that number may be too low. So don't throw "the last one" with everything: more could come along
    private int number;             // the ball we're on, or the last one. 0 is the first of four, 3 the last
    private int perfect;            // rounds in a row where every ball went out alone
    private boolean allAlone;       // no mistake in this round so far
    private int taps;
    private int singles;
    private int doubles;
    private int nothings;           // taps in a row where nothing came out
    private int outThisRound;
    private boolean didAll;         // it already shot all of them at once
    private double lastOutAt;       // when the last ball went out
    private int slipped;            // balls that got past the closed trigger while the wheel was on

    // This ball
    private boolean tapped;         // somebody asked for one. It remembers one tap, not more
    private boolean wantAll;
    private boolean pickUpNow;
    private int tries;
    private double backNow;
    private boolean intakeBacksUp;
    private boolean withIntake;
    private double tapAt;
    private double openedAt;
    private double pushedAt;
    private double stoppedAt;
    private double feltAt;
    private int outNow;
    private boolean blind;          // the program stood still in the middle of a push. A ball may have left, and nobody felt it
    private double mostMissing;     // also when it was too little for a ball
    private double wheelBefore;
    private double lowestWheel;
    private double voltsBefore;
    private double lowestVolts;
    private double mostAmps;
    private int seatTries;
    private double seatSeconds;
    private boolean seated;             // a ball is at the trigger
    private final ElapsedTime sinceSeated = new ElapsedTime();
    private boolean retrying;           // it's reloading in the middle of a shot, because nothing came out
    private boolean windBack;           // FREE after a shot: pull back as far as we pushed
    private boolean pulled;
    private final ElapsedTime sincePulled = new ElapsedTime();
    private double ticksAtPush;
    private double ticksAtFelt;
    private double ticksPulled;
    private double ticksAtSeat;
    private boolean waitingToWrite;     // the last ball's line isn't written until SEAT tells us if the next one is still there
    private String resultNow = "";
    private String reasonNow = "";

    private String lastResult = "";
    protected String why = "";
    private boolean finishing;
    private BufferedWriter file;

    OneBall(String name, boolean byItself) {
        this.name = name;
        this.byItself = byItself;
    }

    @Override
    public void init() {
        robot = new Robot(hardwareMap, name);
        robot.turret.leaveAlone();
        robot.balls.setOnBoard(0);
        telemetry.setMsTransmissionInterval(100);
        load();
    }

    @Override
    public void init_loop() {
        if (byItself) telemetry.addLine("It does everything BY ITSELF after PLAY: picks up four, counts down, and SHOOTS THEM OVER THE INTAKE.");
        else showButtons();
        telemetry.addLine("Safety glasses on. Point the intake away from people. Roll the balls in from the side.");
        telemetry.addLine("Nothing in the robot, nobody near it? Press PLAY.");
        robot.initTask(gamepad1, telemetry);
    }

    @Override
    public void start() {
        Robot.forgetPresses(gamepad1);
        Robot.forgetPresses(gamepad2);
        try {
            File folder = Measured.file.getParentFile();
            folder.mkdirs();
            file = new BufferedWriter(new FileWriter(new File(folder, "feed-one-" + System.currentTimeMillis() / 1000 + ".csv")));
        } catch (IOException e) {
            file = null;        // it works without it
        }
        write("# " + name + ". " + describe());
        write("round,ball,rpm,tries,back_s,intake,tap_at,open_at,push_at,felt_at,stop_at,balls_out,rpm_lost,wheel_before,wheel_low,"
                + "volts_before,volts_low,transfer_amps,seat_s,seat_tries,ticks_push,ticks_felt,ticks_back,ticks_seat,encoder,gentle,result,why");
        newLoad();
        if (byItself) startRound();
    }

    // ------------------------------------------------------------------ what "Film Shots" does differently

    /** Before every round. The round can change the wheel's speed. */
    protected void planRound() {
    }

    /** Shoot this round's balls all at once? */
    protected boolean isBurst() {
        return false;
    }

    /** At least this many seconds between ball "ball" (1 to 3) and the one before it. Only when it runs by itself. */
    protected double secondsBefore(int ball) {
        return 0;
    }

    /** What it says before the wheel starts. */
    protected String getWarning() {
        return "Shooting in three seconds. Stand clear.";
    }

    /** Is it done? Then why, or null to go on. */
    protected String whyDone(int perfect) {
        if (perfect >= 5) return "Five rounds in a row where every ball went out alone.";
        return round >= 15 ? "15 rounds are done." : null;
    }

    /** This load is empty. Returns false to do the same round again. */
    protected boolean isRoundGood(int out) {
        return true;
    }

    // ------------------------------------------------------------------ every loop

    @Override
    public void loop() {
        robot.look();
        buttons();
        robot.drivePowers(0, 0, 0);
        boolean spinning = isWheelOn();
        robot.spin(spinning ? rpm : 0);
        if (!robot.now.wheelReady) sinceNotReady.reset();
        if (!spinning || robot.now.wheelRpm > 400) wheelStuck.reset();
        if (wheelStuck.seconds() > 0.5) {
            stop("The wheel can't turn, so a ball is stuck in it (or its encoder wires are out). Press STOP, turn the robot off, and take the ball out.");
        }
        watchTheWheel(spinning);

        switch (step) {
            case PICK_UP:
                pickUp();
                break;
            case UNJAM:
                move(-1, 0, false);
                if (inStep.seconds() > 0.2) {
                    robot.balls.setOnBoard(countBefore);
                    goTo(Step.PICK_UP);
                }
                break;
            case FREE:
                pullBack();
                break;
            case COUNT_DOWN:
                move(0, 0, false);
                if (inStep.seconds() > 3) goTo(Step.SPIN_UP);
                break;
            case SPIN_UP:
                move(0, 0, false);
                // A moment at full speed, so it knows what the wheel does without a ball. (At 3000 a good wheel leaves the "ready" range for a
                // moment once or twice a second. That's fine too, as long as it's close.)
                // If it already "feels" balls here, it's still learning how hard this wheel turns today. Then wait until that's over.
                boolean close = robot.now.wheelRpm > 0.95 * rpm;
                boolean fast = sinceNotReady.seconds() > 1.5 || (inStep.seconds() > 4 && close);
                if (fast && sinceGhost.seconds() > 1.5) goTo(Step.SEAT);
                else if (inStep.seconds() > (close ? 10 : 6)) {
                    finish(String.format(Locale.US, close ? "The wheel doesn't hold %.0f RPM steadily. Does it rub on something, or is the power wire of one wheel motor out? Run 2 Shooter Tuner."
                            : "The wheel only got to %.0f RPM. Run 2 Shooter Tuner.", robot.now.wheelRpm));
                }
                break;
            case SEAT:
                seat();
                break;
            case READY:
                ready();
                break;
            case OPEN:
                move(0, 0, true);
                if (inStep.seconds() > Settings.Trigger.SECONDS && sinceNotReady.seconds() > 0.05) {
                    openedAt = robot.now.time;
                    startTry();
                } else if (inStep.seconds() > 4) {
                    stop(String.format(Locale.US, "The wheel can't hold %.0f RPM any more (it's at %.0f). Is the battery empty?", rpm, robot.now.wheelRpm));
                }
                break;
            case BACK:
                move(intakeBacksUp ? -1 : 0, -1, true);
                if (inStep.seconds() >= backNow) startPush();
                break;
            case PUSH:
                push();
                break;
            case LOOK:
                move(0, 0, triggerOpen);
                lookForBall();
                break;
            case CLOSE:
                move(0, 0, false);
                if (inStep.seconds() > Settings.Trigger.SECONDS) goTo(Step.SEAT);
                break;
            case ALL:
                shootAll();
                break;
            case CLEAR:
                // The wheel keeps turning a little longer, so a late ball can't get stuck in it.
                move(0, 0, triggerOpen);
                if (inStep.seconds() > 0.7) emptied();
                break;
            case OUT:
                move(-1, -1, false);
                // Four of them need about four seconds
                if (byItself || finishing ? inStep.seconds() > (outThisRound < 4 ? ALL_OUT_SECONDS : OUT_SECONDS) : !gamepad1.left_bumper && inStep.seconds() > 0.3) endRound();
                break;
            case PAUSE:
                move(0, 0, false);
                if (inStep.seconds() > 5) afterPause();
                break;
            case SIGNAL:
                int part = (int) (inStep.seconds() / 0.7);
                move(part >= 4 ? 0 : part % 2 == 0 ? 0.5 : -0.5, 0, false);
                if (part >= 4) goTo(Step.DONE);
                break;
            case IDLE:
            case STOPPED:
            case DONE:
                // The trigger stays where it is. If somebody stopped it in the middle of a shot, a ball may be in there.
                move(0, 0, triggerOpen);
                break;
        }
        robot.now.note = note();
        robot.act();
        show();
    }

    /** Exactly this. 1 is forward, -1 backward, 0 off. */
    private void move(double intake, double transfer, boolean openTrigger) {
        triggerOpen = openTrigger;
        robot.runByHand(intake, transfer, openTrigger);
    }

    private void buttons() {
        boolean ps = !gamepad1.start;       // START + A is for connecting a gamepad
        boolean a = gamepad1.aWasPressed() && ps;
        boolean b = Robot.circleWasPressed(this);
        boolean y = gamepad1.yWasPressed();
        boolean r1 = gamepad1.rightBumperWasPressed();
        if (b && step != Step.DONE) {
            stop(byItself ? "Stopped. Cross (A) pushes the balls out and starts over." : "Stopped.");
            return;
        }
        if (step == Step.DONE || finishing) return;
        if (byItself) {
            if (step == Step.STOPPED && a) goTo(Step.OUT);
            return;
        }
        if (step == Step.IDLE || step == Step.PICK_UP) {
            // The wheel is off here.
            if (gamepad1.left_bumper) goTo(Step.OUT);
            else if (a) countDown();
            else if (r1 && step == Step.PICK_UP) goTo(Step.IDLE);
            else if (r1 && loaded > 0 && robot.balls.getOnBoard() > 0) {
                // It would push them right through the closed trigger.
                why = "Balls are still in it. Cross (A) shoots them, or hold L1 until they're all out. Then R1.";
                telemetry.speak("Balls are still in it.");
            }
            else if (r1) {
                newLoad();
                if (triggerOpen) free(Step.PICK_UP);
                else goTo(Step.PICK_UP);
            }
        } else if (isWheelOn()) {
            // A tap while it's still busy with the last one is remembered. Another one after that isn't.
            if (a && step != Step.SPIN_UP) {
                if (!tapped) tapAt = robot.now.time;
                tapped = true;
            }
            if (y && step != Step.SPIN_UP) wantAll = true;
        }
    }

    private boolean isWheelOn() {
        switch (step) {
            case SPIN_UP:
            case SEAT:
            case READY:
            case OPEN:
            case BACK:
            case PUSH:
            case LOOK:
            case CLOSE:
            case ALL:
            case CLEAR:
                return true;
            case FREE:
                return afterFree == Step.SEAT || afterFree == Step.CLEAR || afterFree == Step.LOOK;
            default:
                return false;
        }
    }

    // ------------------------------------------------------------------ picking up

    private void pickUp() {
        robot.stopByHand();
        triggerOpen = false;
        // Twelve seconds on, three off, so the motor doesn't get hot when nobody rolls any balls.
        boolean resting = inStep.seconds() % 15 > 12;
        robot.askIntake(resting ? Intake.Ask.OFF : Intake.Ask.IN);
        int count = robot.balls.getOnBoard();
        if (count < 3) {
            countBefore = count;
            gotThreeAt = inStep.seconds();
        }
        if (count == 0 || robot.transfer.hasBallAtTrigger() || resting) firstBallAt = Double.NaN;
        else if (Double.isNaN(firstBallAt)) firstBallAt = robot.now.time;
        else if (robot.now.time - firstBallAt > REACHES_TRIGGER) {
            // Ball one should be at the trigger by now, and then the transfer can't turn. Maybe the trigger never got the message.
            write(String.format(Locale.US, "# %.2f: ball one didn't get stuck at the trigger", robot.now.time));
            if (closedAgain) {
                stop("Ball one never got to the trigger, or THE TRIGGER ISN'T HOLDING. Everything is off. Look at the trigger.");
                return;
            }
            closedAgain = true;
            firstBallAt = Double.NaN;
            robot.trigger.sendAgain();
        }
        if (!robot.balls.isFull()) sinceFull.reset();
        // The intake stops by itself, once ball four is all the way in.
        if (!robot.balls.isFull() || (robot.intake.getState() != Intake.State.OFF && sinceFull.seconds() < 0.5)) return;
        // Two balls side by side get stuck in the intake, and that feels like four. The count then jumps from one or two
        // straight to four. So let go of them and try again.
        if (gotThreeAt >= 0 && inStep.seconds() - sinceFull.seconds() - gotThreeAt < 0.35 && jams < 3) {
            jams++;
            goTo(Step.UNJAM);
        } else if (byItself) countDown();
        else {
            telemetry.speak("Four balls.");
            goTo(Step.IDLE);
        }
    }

    /** The wheel starts in three seconds. */
    private void countDown() {
        loaded = robot.balls.getOnBoard();
        left = loaded;          // if it thinks it's empty, SEAT finds out
        unsure = loaded < 4;    // the fourth one may just be rolling in
        tapped = wantAll = retrying = false;
        waitingToWrite = false;
        slipped = nothings = outThisRound = 0;
        didAll = false;
        lastOutAt = -99;
        why = resultNow = reasonNow = "";
        telemetry.speak(getWarning());
        if (triggerOpen) free(Step.COUNT_DOWN);
        else goTo(Step.COUNT_DOWN);
    }

    // ------------------------------------------------------------------ one ball

    /** Pull the next ball out of the trigger's way, and then close it. Never the other way around, or it pinches a ball. */
    private void pullBack() {
        if (!pulled) {
            boolean farEnough;
            if (!windBack) farEnough = inStep.seconds() > 0.15;
            else if (!robot.transfer.hasEncoder()) farEnough = inStep.seconds() > PULL_BACK;
            else {
                // Back to where this push started. Then the next ball is one ball away from the trigger.
                double pushed = ticksAtFelt - ticksAtPush;
                double now = robot.transfer.getTicks() - ticksAtPush;
                farEnough = inStep.seconds() > 0.35 || (inStep.seconds() > 0.05 && now * Math.signum(pushed) <= 0);
            }
            if (farEnough) {
                pulled = true;
                sincePulled.reset();
                ticksPulled = robot.transfer.getTicks();
                robot.trigger.sendAgain();
            }
        }
        move(0, pulled ? 0 : -1, !pulled);
        if (pulled && sincePulled.seconds() > Settings.Trigger.SECONDS) goTo(afterFree);
    }

    /** Reload. The trigger is closed, and this gently brings the next ball up to it. */
    private void seat() {
        if (!robot.trigger.isClosed()) {
            move(0, 0, false);
            return;
        }
        if (left == 1 && !unsure) {     // the last one, see the top of this file
            seated = false;
            seatDone();
            return;
        }
        boolean stuck = robot.transfer.hasBallAtTrigger();
        double seconds = inStep.seconds();
        double back = SEAT_BACK[seatTries];
        // After backing up, everything is off for a moment. A motor that has to turn around pulls so many amps that it looks stuck.
        double start = back == 0 ? 0 : back + 0.15;
        boolean backingUp = seconds < back;
        boolean given = seconds > start && isSeatOver(seconds - start);
        if (backingUp) move(-1, -1, false);
        else if (stuck || given || seconds < start) move(0, 0, false);
        else move(intakePushes(seconds - start) ? 1 : 0, 1, false);
        if (backingUp || (!stuck && !given)) return;
        seatSeconds += seconds;
        // A ball that's all alone could fall out the front if it backs up too long, so then only try twice.
        if (!stuck && ++seatTries < (left > 1 || didAll ? SEAT_BACK.length : unsure ? 2 : 1)) {
            inStep.reset();
            return;
        }
        seated = stuck;
        checkTheCount(stuck);
        seatDone();
    }

    /** Off, a short push, off, a bit longer push, and so on. */
    private boolean intakePushes(double seconds) {
        for (double push : SEAT_PUSHES) {
            seconds -= SEAT_ALONE;
            if (seconds < 0) return false;
            seconds -= push * gentle;
            if (seconds < 0) return true;
        }
        return false;
    }

    private boolean isSeatOver(double seconds) {
        double all = SEAT_ALONE;
        for (double push : SEAT_PUSHES) all += SEAT_ALONE + push * gentle;
        return seconds > all;
    }

    private void seatDone() {
        move(0, 0, false);
        sinceSeated.reset();
        ticksAtSeat = robot.transfer.getTicks();
        if (retrying && left > 0) {     // the same ball again
            retrying = false;
            goTo(Step.OPEN);
            return;
        }
        retrying = false;
        writeBall();
        goTo(left == 0 ? Step.CLEAR : Step.READY);
    }

    /** Now we know if there really is another ball. That's the best check of what we felt. */
    private void checkTheCount(boolean ballThere) {
        if (ballThere && left == 0 && nothings < 3) {       // after three times four pushes it's stuck, so don't try forever
            left = 1;           // we thought it was empty
            unsure = true;
            reasonNow += " There's still a ball, so it had one more than we thought, or it felt one that wasn't there.";
        } else if (!ballThere && left > 1) {
            // Maybe there's only one, and that one never gets there by itself.
            reasonNow += " It should have " + left + " more, but nothing gets to the trigger.";
            left = 1;
        }
    }

    private void ready() {
        move(0, 0, false);
        boolean go = byItself && inStep.seconds() > 0.4 && sinceNotReady.seconds() > 0.2;
        if (go && isBurst() && !didAll) wantAll = true;
        if (wantAll) {
            tapped = wantAll = false;
            didAll = true;
            outNow = 0;
            allAlone = false;
            goTo(Step.ALL);
            return;
        }
        if (go && !tapped && robot.now.time - lastOutAt > secondsBefore(Math.max(0, Math.min(3, 4 - left)))) {
            tapped = true;
            tapAt = robot.now.time;
        }
        if (inStep.seconds() > 45) {        // nobody is doing anything, so don't leave the wheel on
            stop("Nobody pressed anything, so the wheel is off. Cross (A) starts it again.");
            return;
        }
        if (!tapped) return;
        if ((left > 1 || (unsure && seated)) && sinceSeated.seconds() > STILL_THERE) {
            goTo(Step.SEAT);        // and then it comes back here
            return;
        }
        tapped = false;
        taps++;
        number = Math.max(0, Math.min(3, 4 - left));        // ball 1 has three behind it, ball 4 has none
        tries = 0;
        outNow = 0;
        blind = false;
        feltAt = Double.NaN;
        mostMissing = 0;
        wheelBefore = lowestWheel = robot.now.wheelRpm;
        voltsBefore = lowestVolts = robot.now.batteryVolts;
        mostAmps = 0;
        ticksAtPush = ticksAtFelt = ticksPulled = Double.NaN;
        resultNow = reasonNow = "";
        waitingToWrite = true;
        goTo(Step.OPEN);
    }

    /** The transfer alone, unless it's the last ball. That one backs up first and gets thrown by both, because no other ball could come along. */
    private void startTry() {
        double[] backUp = {0.10, 0.15, 0.25, 0.35};
        boolean lastBall = left == 1 && !(seated && (unsure || (tries == 0 && sinceSeated.seconds() < STILL_THERE)));
        // Any other ball only gets that when two tries didn't work. The very last try is with the intake, because two balls are better than a stuck one.
        backNow = lastBall ? backUp[tries] : tries >= 2 ? 0.10 : 0;
        intakeBacksUp = lastBall && tries > 0;      // the first time the transfer alone was enough on the real robot
        withIntake = lastBall || tries == TRIES - 1;
        tries++;
        if (backNow > 0) goTo(Step.BACK);
        else startPush();
    }

    private void startPush() {
        pushedAt = robot.now.time;
        ticksAtPush = robot.transfer.getTicks();
        goTo(Step.PUSH);
        move(withIntake ? 1 : 0, 1, true);
    }

    private void push() {
        mostAmps = Math.max(mostAmps, robot.now.transferAmps);
        lowestVolts = Math.min(lowestVolts, robot.now.batteryVolts);
        if (outNow == 0 && !withIntake && robot.getDt() > 0.2 && inStep.seconds() > 0.2) {
            blind = true;                       // don't push again, or the next one goes too. Pull back and look first
            stoppedAt = robot.now.time;
            ticksAtFelt = robot.transfer.getTicks();
            windBack = true;
            free(Step.LOOK);
            move(0, -1, true);
            return;
        }
        if (outNow > 0) {
            // It's out. Turn around right now, before the next one gets there.
            stoppedAt = robot.now.time;
            windBack = true;
            free(Step.LOOK);
            move(0, -1, true);
        } else if (inStep.seconds() > (tries == 1 ? longest[number] : LONGEST_PUSH)) {
            stoppedAt = robot.now.time;
            move(0, 0, true);
            goTo(Step.LOOK);
        } else move(withIntake ? 1 : 0, 1, true);
    }

    private void lookForBall() {
        lowestVolts = Math.min(lowestVolts, robot.now.batteryVolts);
        if (outNow > 0) {
            if (feeler.isFeeling()) return;
            if (triggerOpen) {          // it came late, after we stopped pushing
                windBack = false;
                free(Step.LOOK);
            } else finishBall();
        } else if (inStep.seconds() > 0.3) {
            if (blind) {                        // most likely one went out. SEAT finds out if it's still there
                outNow = 1;
                unsure = true;
                feltAt = stoppedAt;
                countShot(feltAt);
                finishBall();
            } else if (tries >= TRIES) finishBall();
            else if (left == 1 && !unsure) startTry();
            else {
                retrying = true;
                windBack = false;
                free(Step.SEAT);
            }
        }
    }

    /** One ball is out, or two, or we gave up. Learn from it. */
    private void finishBall() {
        int n = number;
        if (outNow > 0) mostMissing = Math.max(mostMissing, feeler.getMost());
        if (outNow == 1 && !blind && feeler.getMost() > feeler.getTwoBalls(withIntake)) {
            outNow = 2;
            unsure = true;                  // or it was one hard ball
            countShot(feltAt + 0.07);       // that's how close together two balls leave
        }
        left = Math.max(0, left - outNow);
        if (outNow == 1) {
            resultNow = "one";
            singles++;
            if (!blind) good[n]++;
            if (blind) reasonNow = "The program stood still for a moment, so nobody felt it.";
            else if (tries > 1) {
                reasonNow = "It took " + tries + " tries.";
                if (longest[n] < LONGEST_PUSH) longest[n] += 0.03;
            }
        } else {
            good[n] = 0;
            allAlone = false;
            if (outNow == 0) {
                resultNow = "nothing";
                reasonNow = String.format(Locale.US, "Nothing came out in %d tries. The most speed it lost was %.0f.", TRIES, mostMissing);
                if (longest[n] < LONGEST_PUSH) longest[n] += 0.03;
            } else {
                resultNow = "two";
                doubles++;
                // It already stops when it feels one. So next time, stop a bit before that.
                longest[n] = Math.max(0.04, Math.min(longest[n], feltAt - pushedAt) - 0.03);
            }
        }
        save();
        nothings = outNow == 0 ? nothings + 1 : 0;
        // Nothing, four times in a row? If it thought this was the last one, there is none. If not, look again.
        if (outNow == 0 && (left == 1 || nothings >= 2)) left = 0;
        windBack = false;
        if (outNow == 0) free(Step.SEAT);
        else goTo(Step.SEAT);
    }

    /** Everything at full power until no more come out. */
    private void shootAll() {
        boolean open = inStep.seconds() > Settings.Trigger.SECONDS;
        move(open ? 1 : 0, open ? 1 : 0, true);
        if (inStep.seconds() > Settings.Trigger.SECONDS + 1.2) {
            lastResult = String.format(Locale.US, "All at once: %d felt.", outNow);
            write(String.format(Locale.US, "# Round %d: %s", round + 1, lastResult));
            left = Math.max(0, left - outNow);
            unsure = true;
            goTo(Step.CLOSE);       // and then SEAT looks if any stayed behind
        }
    }

    // ------------------------------------------------------------------ feeling the balls

    private void watchTheWheel(boolean spinning) {
        lowestWheel = Math.min(lowestWheel, robot.now.wheelRpm);
        // A wheel that's always a bit too slow is never "ready". Watch it too, or it would go on and feel balls that aren't there.
        boolean almost = inStep.seconds() > 2.5 && robot.now.wheelRpm > 0.95 * rpm;
        boolean watching = spinning && (step != Step.SPIN_UP || sinceNotReady.seconds() > 0.1 || almost);
        double lost = robot.shooter.getWheel().getLostRpm();
        boolean felt = feeler.update(robot.now.time, lost, rpm - robot.now.wheelRawRpm, watching);
        // All at once they come out right behind each other. Then count them the way TeleOp does.
        double bite = Settings.Counting.RPM_PER_BALL * rpm / Settings.Counting.AT_RPM;
        if (counter.update(lost, step == Step.ALL, robot.getDt(), bite) && (left == 0 || outNow < left)) {
            outNow++;
            countShot(robot.now.time);
        }
        if (step == Step.ALL) return;
        if (step == Step.PUSH || step == Step.LOOK) mostMissing = Math.max(mostMissing, feeler.isFeeling() ? feeler.getMost() : feeler.getMissing());
        if (felt && step == Step.SPIN_UP) sinceGhost.reset();           // no ball can leave yet, so that was the wheel settling
        else if (felt) {
            countShot(robot.now.time);
            boolean ourShot = step == Step.PUSH || step == Step.LOOK || step == Step.BACK || step == Step.OPEN || (step == Step.FREE && afterFree == Step.LOOK);
            if (ourShot) {
                blind = false;
                if (outNow == 0) {
                    feltAt = robot.now.time;
                    ticksAtFelt = robot.transfer.getTicks();
                }
                outNow++;
            } else if (step != Step.CLEAR) slippedOut();
        }

        // While the wheel is off it stands still. If it turns anyway, a ball went through it, and the trigger should have stopped that.
        double raw = robot.now.wheelRawRpm;
        boolean closedAndOff = !spinning && step != Step.OUT && step != Step.DONE && step != Step.STOPPED && step != Step.SIGNAL;
        if (!closedAndOff) wheelStill.reset();
        else if (raw > 20 && wheelStill.seconds() < 1.5) wheelStill.reset();        // it's still slowing down
        else if (raw > 100 && step != Step.IDLE) stop(NOT_HOLDING);
    }

    /** So the log gets a line for this ball. We feel it a moment after it touched the wheel. */
    private void countShot(double feltAt) {
        outThisRound++;
        lastOutAt = feltAt;
        robot.addShotWeMissed(feltAt - 0.06);
    }

    /** One got past the closed trigger. So the last tap gave two balls, not one. Push more gently from now on. */
    private void slippedOut() {
        left = Math.max(0, left - 1);
        allAlone = false;
        slipped++;
        unsure = true;          // or it was only a bump
        gentle = Math.max(0.5, gentle * 0.75);
        reasonNow += " One more got past the closed trigger while it was reloading.";
        write(String.format(Locale.US, "# %.2f: one slipped out during %s", robot.now.time, step));
        if (resultNow.equals("one")) {
            resultNow = "two";
            singles--;
            doubles++;
            good[number] = 0;
        }
        lastResult = "Ball " + (number + 1) + ": " + resultNow + ". " + reasonNow.trim();
        save();
        if (slipped >= 2 || (resultNow.isEmpty() && !retrying)) stop(NOT_HOLDING);
        else goTo(Step.CLOSE);
    }

    // ------------------------------------------------------------------ rounds

    /** Forget the last balls. */
    private void newLoad() {
        jams = 0;
        closedAgain = false;
        firstBallAt = Double.NaN;
        outThisRound = 0;
        tapped = wantAll = false;
        allAlone = true;
        robot.trigger.sendAgain();
        why = "";
    }

    private void startRound() {
        newLoad();
        planRound();
        feeler.setRpm(rpm);
        robot.balls.setOnBoard(0);
        telemetry.speak(round == 0 ? "Ready for balls." : "Ready for four more balls.");
        goTo(Step.PICK_UP);
    }

    /** SEAT found no more balls, so this load is done. */
    private void emptied() {
        if (loaded > 0) {
            boolean good = allAlone && loaded == 4 && outThisRound == 4;
            perfect = good ? perfect + 1 : 0;
            write(String.format(Locale.US, "# Round %d: %s, %d out. Perfect rounds in a row: %d. %s", round + 1, good ? "every ball went out alone" : "not perfect", outThisRound, perfect, describe()));
            if (isRoundGood(outThisRound)) round++;
        }
        loaded = 0;
        robot.balls.setOnBoard(0);
        if (byItself || finishing) goTo(Step.OUT);
        else {
            if (unsure) why = "Did all of them come out? If not, hold L1 until they do.";
            telemetry.speak("Empty.");
            goTo(Step.IDLE);
        }
    }

    /** It just pushed everything out the front. */
    private void endRound() {
        robot.balls.setOnBoard(0);
        loaded = 0;
        if (finishing) goTo(Step.SIGNAL);
        else if (!byItself) goTo(Step.IDLE);
        else {
            telemetry.speak("Stay back. I am still running.");
            goTo(Step.PAUSE);
        }
    }

    private void afterPause() {
        String done = whyDone(perfect);
        if (done != null) finish(done);
        else if (robot.now.batteryVolts < LOWEST_VOLTS) finish(String.format(Locale.US, "The battery is down to %.1f volts. Put in a full one.", robot.now.batteryVolts));
        else startRound();
    }

    private void finish(String reason) {
        if (finishing) return;
        finishing = true;
        why = reason;
        write("# " + reason + " " + describe());
        telemetry.speak("Done.");
        goTo(step == Step.PAUSE ? Step.SIGNAL : Step.OUT);      // the signal is at half power, so it has to be empty first
    }

    /** Everything off, right now. */
    private void stop(String reason) {
        if (step == Step.STOPPED) return;
        writeBall();
        why = finishing ? why + " " + reason : reason;      // why it was finishing may not have been on the screen yet
        finishing = false;                                  // or no button would work anymore
        lastResult = "";
        write(String.format(Locale.US, "# %.2f: %s", robot.now.time, reason));
        if (!reason.equals("Stopped.")) telemetry.speak(reason.startsWith("THE TRIGGER") ? "The trigger did not hold." : "Stopped.");
        tapped = wantAll = false;
        robot.stopByHand();
        robot.askIntake(Intake.Ask.OFF);
        robot.spin(0);
        wheelStill.reset();
        goTo(byItself ? Step.STOPPED : Step.IDLE);
    }

    // ------------------------------------------------------------------ showing and saving

    private void free(Step next) {
        afterFree = next;
        pulled = false;
        goTo(Step.FREE);
    }

    private void goTo(Step next) {
        step = next;
        inStep.reset();
        if (next == Step.SPIN_UP) {
            sinceNotReady.reset();
            sinceGhost.reset();
        }
        if (next == Step.CLOSE || next == Step.FREE || next == Step.PICK_UP) robot.trigger.sendAgain();     // in case it gets lost
        if (next == Step.PICK_UP) gotThreeAt = -1;
        if (next == Step.SEAT) {
            seatTries = 0;
            seatSeconds = 0;
            robot.transfer.startReload();
        } else robot.transfer.stopReload();
    }

    private void load() {
        double[] saved = SmallFile.load(FILE, 9);
        if (saved == null) return;
        for (double number : saved) if (Double.isNaN(number)) return;
        for (int i = 0; i < 4; i++) {
            longest[i] = Math.max(0.04, Math.min(LONGEST_PUSH, saved[i]));
            good[i] = saved[4 + i];
        }
        gentle = Math.max(0.5, Math.min(1, saved[8]));
    }

    private void save() {
        if (rpm != NORMAL_RPM) return;
        SmallFile.save(FILE, longest[0], longest[1], longest[2], longest[3], good[0], good[1], good[2], good[3], gentle);
    }

    private String describe() {
        StringBuilder text = new StringBuilder("Good in a row for ball 1 to 4:");
        for (int i = 0; i < 4; i++) {
            text.append(String.format(Locale.US, " %.0f", good[i]));
            if (longest[i] < LONGEST_PUSH) text.append(String.format(Locale.US, " (pushes %.2f s)", longest[i]));
        }
        if (gentle < 1) text.append(String.format(Locale.US, ", reloads at %.0f%%", gentle * 100));
        return text.append(".").toString();
    }

    /** This goes into the log next to every loop. */
    private String note() {
        String ticks = String.format(Locale.US, " ticks %.0f", robot.transfer.getTicks());
        if (step == Step.IDLE || step == Step.PICK_UP || step == Step.DONE || step == Step.STOPPED) return step + ticks;
        return String.format(Locale.US, "r%d ball %d %s left %d try %d out %d missing %.0f", round + 1, Math.max(0, Math.min(3, 4 - left)) + 1, step, left, tries, outNow, feeler.getMissing()) + ticks;
    }

    private void writeBall() {
        if (!waitingToWrite) return;
        waitingToWrite = false;
        write(String.format(Locale.US, "%d,%d,%.0f,%d,%.2f,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%.0f,%.0f,%.0f,%.2f,%.2f,%.1f,%.2f,%d,%.0f,%.0f,%.0f,%.0f,%d,%.2f,%s,%s",
                round + 1, number + 1, rpm, tries, backNow, withIntake ? 1 : 0, tapAt, openedAt, pushedAt, feltAt, stoppedAt, outNow, mostMissing,
                wheelBefore, lowestWheel, voltsBefore, lowestVolts, mostAmps, seatSeconds, seatTries,
                ticksAtPush, ticksAtFelt, ticksPulled, ticksAtSeat, robot.transfer.hasEncoder() ? 1 : 0, gentle, resultNow, reasonNow.trim().replace(',', ';')));
        lastResult = "Ball " + (number + 1) + ": " + resultNow + ". " + reasonNow.trim();
        RobotLog.ii("OneBall", lastResult);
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

    protected void showProgress() {
        telemetry.addData("Exactly one ball", "%d of %d taps. Two came out: %d", singles, taps, doubles);
        telemetry.addData("Round", "%d. Perfect rounds in a row: %d", round + 1, perfect);
    }

    private void showButtons() {
        telemetry.addLine("R1 = pick up four.   L1 (hold) = push them out the front.");
        telemetry.addLine("Cross (A) = start the wheel. When it says READY: Cross = ONE ball, Triangle (Y) = all of them.");
        telemetry.addLine("Circle (B) = stop everything.");
    }

    private void show() {
        switch (step) {
            case IDLE:
                if (!why.isEmpty()) telemetry.addLine(why);
                telemetry.addLine("EVERYTHING IS OFF.   Balls in it: " + robot.balls.getOnBoard());
                showButtons();
                break;
            case PICK_UP:
            case UNJAM:
                telemetry.addLine("ROLL FOUR BALLS AT IT. The wheel is off.");
                telemetry.addData("Balls in it", robot.balls.getOnBoard());
                if (!byItself) telemetry.addLine("R1 = stop picking up.   Cross (A) = that's enough, start the wheel.");
                break;
            case COUNT_DOWN:
                telemetry.addLine("SHOOTING OVER THE INTAKE IN " + (int) Math.ceil(3 - inStep.seconds()) + "   STAND CLEAR");
                break;
            case READY:
                telemetry.addLine("READY.   " + left + " left.   " + (byItself ? "" : "Cross (A) = ONE BALL   Triangle (Y) = ALL"));
                break;
            case PAUSE:
                telemetry.addLine("STAY BACK. It picks up again in a moment.");
                break;
            case SIGNAL:
            case DONE:
                telemetry.addLine("DONE. " + why);
                break;
            case STOPPED:
                telemetry.addLine(why);
                break;
            case SPIN_UP:
                telemetry.addLine("THE WHEEL IS STARTING. STAND CLEAR.");
                break;
            case SEAT:
            case CLOSE:
            case FREE:
                telemetry.addLine("RELOADING. WAIT FOR READY.   " + left + " left");
                break;
            case CLEAR:
            case OUT:
                telemetry.addLine("EMPTYING. STAND CLEAR.");
                break;
            default:
                telemetry.addLine("SHOOTING. STAND CLEAR.   " + left + " left");
                break;
        }
        if (step != Step.IDLE) telemetry.addLine("Circle (B) = stop everything.");
        if (!lastResult.isEmpty()) telemetry.addLine(lastResult);
        showProgress();
        telemetry.addData("Wheel", "%.0f RPM", robot.now.wheelRpm);
        telemetry.addData("Transfer's encoder", robot.transfer.hasEncoder() ? "works" : "nothing yet. It also works without it");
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
