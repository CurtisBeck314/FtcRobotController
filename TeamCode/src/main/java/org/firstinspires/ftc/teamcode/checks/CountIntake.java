package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.BallCounter;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Measured;
import org.firstinspires.ftc.teamcode.robot.Robot;

/**
 * Teaches the intake counter what a ball feels like, and then tests the stop at four.
 *
 * Robot up on blocks, or on the floor with somebody rolling balls at it. Fingers out of the intake.
 * The transfer runs too, just like in a match, and the trigger stays closed so the balls stop there.
 *
 *   D-pad up/down   how many balls you're going to feed it
 *   A               run the intake. Feed it that many balls, one at a time, then press A again.
 *   Y               the number of balls was wrong, forget that round
 *   X               test the real thing: runs until it counts four, then it should stop and spit. X again cancels.
 *   Left bumper     run backward (hold) to empty it
 *   B               stop
 *
 * Do the A part three or more times. Like "3 Count Shots", it replays the recording with lots of
 * numbers and keeps the middle of the ones that counted right.
 *
 * It uses the intake's encoder if it's plugged in, and the motor's current if not. Plugging in the encoder
 * wire is better. The current is noisier and takes longer to read.
 */
@TeleOp(name = "4 Count Intake", group = "2 Tests")
public class CountIntake extends OpMode {
    enum Step { WAIT, RECORD, TEST_STOP }

    private static final int MOST_LOOPS = 6000;     // about 40 seconds
    private static final int TRIES = 40;

    private Robot robot;
    private Step step = Step.WAIT;
    private final ElapsedTime inStep = new ElapsedTime();
    private int feeding = 4;
    private int countedBefore;
    private String result = "";

    // The recording: how much slower than normal the intake was (or how many amps above normal), every loop
    private final double[] dips = new double[MOST_LOOPS];
    private int loops;
    private boolean usedCurrent;
    private double biggestDip;

    private final int[] right = new int[TRIES];
    private final boolean[] rightThisRound = new boolean[TRIES];
    private int rounds;
    private boolean canForget;              // there's a last round, and it hasn't been forgotten yet
    private double[] numbersBefore;         // the four counting numbers before this program changed them

    @Override
    public void init() {
        robot = new Robot(hardwareMap, "Count Intake");
        numbersBefore = new double[]{Settings.Counting.INTAKE_DROP, Settings.Counting.INTAKE_RISE,
                Settings.Counting.INTAKE_AMPS_DROP, Settings.Counting.INTAKE_AMPS_RISE};
        robot.balls.setOnBoard(0);
        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Empty the robot. Fingers out of the intake. Press PLAY.");
        robot.initTask(gamepad1, telemetry);
    }

    @Override
    public void start() {
        Robot.forgetPresses(gamepad1);
    }

    @Override
    public void loop() {
        robot.look();
        // Read these every loop, or a press that nobody looked at would start the intake later.
        boolean a = gamepad1.aWasPressed() && !gamepad1.start;     // START + A is for connecting a gamepad
        boolean x = gamepad1.xWasPressed();
        boolean y = gamepad1.yWasPressed();
        if (gamepad1.bWasPressed()) goTo(Step.WAIT);

        switch (step) {
            case WAIT:
                robot.askIntake(gamepad1.left_bumper ? Intake.Ask.OUT : Intake.Ask.OFF);
                if (gamepad1.dpadUpWasPressed()) feeding = Math.min(4, feeding + 1);
                if (gamepad1.dpadDownWasPressed()) feeding = Math.max(1, feeding - 1);
                if (y) forgetRound();
                if (a) {
                    loops = 0;
                    biggestDip = 0;
                    countedBefore = robot.balls.getTakenIn();
                    goTo(Step.RECORD);
                } else if (x) {
                    robot.balls.setOnBoard(0);
                    goTo(Step.TEST_STOP);
                }
                break;

            case RECORD:
                robot.askIntake(Intake.Ask.ANYWAY);
                record();
                if (a) {
                    finishRound();
                    goTo(Step.WAIT);
                }
                break;

            case TEST_STOP:
                robot.askIntake(Intake.Ask.IN);
                if (x) goTo(Step.WAIT);
                else if (robot.balls.isFull() && inStep.seconds() > 1 && robot.intake.getState() == Intake.State.OFF) {
                    result = "Counted four and stopped. How many are really in there?";
                    goTo(Step.WAIT);
                }
                break;
        }
        robot.act();
        show();
    }

    private void record() {
        if (loops == MOST_LOOPS || inStep.seconds() < Settings.Counting.INTAKE_START_SECONDS + 0.05) return;
        dips[loops++] = robot.intake.getDip();
        biggestDip = Math.max(biggestDip, robot.intake.getDip());
        usedCurrent = robot.intake.isUsingCurrent();
    }

    /** The numbers to try. For speed: 4% to 43% slower. For current: 0.2 to 8 amps more. */
    private double tryNumber(int i) {
        return usedCurrent ? 0.2 * (i + 1) : 0.04 + 0.01 * i;
    }

    private void finishRound() {
        int counted = robot.balls.getTakenIn() - countedBefore;
        rounds++;
        canForget = true;
        for (int i = 0; i < TRIES; i++) {
            rightThisRound[i] = replay(tryNumber(i)) == feeding;
            if (rightThisRound[i]) right[i]++;
        }
        result = "You fed it " + feeding + ", it counted " + counted + ".\n" + pickMiddle();
    }

    /** Run the counter again on the recording, as if the drop to look for had been this much. */
    private int replay(double drop) {
        BallCounter counter = new BallCounter();
        for (int i = 0; i < loops; i++) counter.update(-dips[i], drop, drop / 2);
        return counter.getCount();
    }

    private String pickMiddle() {
        int best = 0;
        for (int wins : right) best = Math.max(best, wins);
        if (best == 0) return "No number counted this right. Did it really take in " + feeding + "? If not, press Y and do it again.";
        int bestStart = 0;
        int bestLength = 0;
        for (int i = 0; i < TRIES; i++) {
            int length = 0;
            while (i + length < TRIES && right[i + length] == best) length++;
            if (length > bestLength) {
                bestStart = i;
                bestLength = length;
            }
            i += length;
        }
        double low = tryNumber(bestStart);
        double high = tryNumber(bestStart + bestLength - 1);
        double middle = Math.sqrt(low * high);
        // Driving hard slows the intake too, by up to 13%. Don't go lower than that, unless the balls are really that soft.
        if (!usedCurrent) middle = Math.max(middle, Math.min(0.13, 0.65 * high));
        Measured.put(usedCurrent ? "Counting.INTAKE_AMPS_DROP" : "Counting.INTAKE_DROP", middle);
        Measured.put(usedCurrent ? "Counting.INTAKE_AMPS_RISE" : "Counting.INTAKE_RISE", middle / 2);
        Measured.save();
        return String.format(java.util.Locale.US, "Anything from %.2f to %.2f gets %d of %d rounds right.\n%s = %.3f (saved)",
                low, high, best, rounds, usedCurrent ? "INTAKE_AMPS_DROP" : "INTAKE_DROP", middle);
    }

    private void forgetRound() {
        if (!canForget) return;
        canForget = false;
        for (int i = 0; i < TRIES; i++) {
            if (rightThisRound[i]) right[i]--;
            rightThisRound[i] = false;
        }
        rounds--;
        // Back to how it was. pickMiddle() saves new ones if the other rounds have some.
        Measured.put("Counting.INTAKE_DROP", numbersBefore[0]);
        Measured.put("Counting.INTAKE_RISE", numbersBefore[1]);
        Measured.put("Counting.INTAKE_AMPS_DROP", numbersBefore[2]);
        Measured.put("Counting.INTAKE_AMPS_RISE", numbersBefore[3]);
        Measured.save();
        result = "Forgot that round. " + (rounds > 0 ? pickMiddle() : "");
    }

    private void goTo(Step next) {
        step = next;
        inStep.reset();
    }

    private void show() {
        switch (step) {
            case WAIT:
                telemetry.addLine("A = run it and feed it " + feeding + " balls (D-pad changes it). X = test the stop at four.\n"
                        + "Y = forget the last round. Hold left bumper = run backward.");
                break;
            case RECORD:
                telemetry.addLine("Feed it " + feeding + " balls, one at a time. Then press A. (B = cancel)");
                telemetry.addData("Counted", robot.balls.getTakenIn() - countedBefore);
                break;
            case TEST_STOP:
                telemetry.addLine("Feed it balls. It should stop by itself after four. (B = stop)");
                telemetry.addData("Counted", robot.balls.getOnBoard());
                break;
        }
        if (!result.isEmpty()) telemetry.addLine(result);
        telemetry.addData("Rounds", rounds + (rounds < 3 ? "   (do at least 3)" : ""));
        telemetry.addData("Feels like", robot.intake.isUsingCurrent()
                ? String.format(java.util.Locale.US, "%.1f amps above normal, most %.1f   (no encoder, so using current)", robot.intake.getDip(), biggestDip)
                : String.format(java.util.Locale.US, "%.0f%% slower than normal, most %.0f%%", robot.intake.getDip() * 100, biggestDip * 100));
        robot.showWarnings(telemetry);
    }

    @Override
    public void stop() {
        if (robot != null) robot.stop();
    }
}
