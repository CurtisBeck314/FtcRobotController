package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Measured;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.ShotCounter;

/**
 * Teaches the shot counter how much one ball slows the wheel. Run "2 Shooter Tuner" first.
 *
 * Point the robot at something safe to shoot at. Safety glasses on.
 *
 *   Right bumper    hold it to pick up balls. It stops at four, and it knows how many it got
 *   Left bumper     hold it to push them back out
 *   D-pad up/down   fix how many are in it, or tell it if you loaded them by hand
 *   A               shoot them all and count them
 *   B               stop
 *   Y               the number of balls was wrong, forget that round
 *
 * The trigger opens while the wheel spins up, and closes again after the round. So it's closed while you load.
 *
 * Do it three or more times. It records the wheel's speed during each round, then replays the recording with
 * lots of different numbers and keeps the ones that count right every time. It uses the one in the
 * middle, because that has the most room for error on both sides.
 */
@TeleOp(name = "3 Count Shots", group = "2 Tests")
public class CountShots extends OpMode {
    enum Step { WAIT, SPIN_UP, SHOOT }

    private static final double SHOOT_SECONDS = 3.5;
    private static final int MOST_LOOPS = 3000;
    /** We try 20, 25, 30 ... 300 RPM for each ball. */
    private static final int FIRST = 20;
    private static final int STEP_SIZE = 5;
    private static final int TRIES = 57;
    /** Never save less than this. The hub's speed reading moves in jumps of 43 RPM, and lower than this they count as balls. */
    private static final double LOWEST = 35;

    private Robot robot;
    private Step step = Step.WAIT;
    private final ElapsedTime inStep = new ElapsedTime();
    private final ElapsedTime sinceNotReady = new ElapsedTime();
    private int loaded = 4;
    private int shotsBefore;
    private String result = "";

    // The recording
    private final double[] lost = new double[MOST_LOOPS];
    private final double[] seconds = new double[MOST_LOOPS];
    private int loops;

    // How many rounds each number got right
    private final int[] right = new int[TRIES];
    private final boolean[] rightThisRound = new boolean[TRIES];
    private int rounds;
    private boolean canForget;              // there's a last round, and it hasn't been forgotten yet
    private double numberBefore;            // RPM_PER_BALL before this program changed it
    private double speedBefore;             // and AT_RPM
    private double shotAt;                  // the wheel speed we shoot at in this program

    @Override
    public void init() {
        robot = new Robot(hardwareMap, "Count Shots");
        robot.turret.leaveAlone();
        numberBefore = Settings.Counting.RPM_PER_BALL;
        speedBefore = Settings.Counting.AT_RPM;
        shotAt = Settings.Spots.STRAIGHT[0];
        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Safety glasses on. It shoots out over the INTAKE side. Point that at something safe. The turret stays where you put it. Press PLAY.");
        robot.initTask(gamepad1, telemetry);
    }

    @Override
    public void start() {
        Robot.forgetPresses(gamepad1);
        Robot.forgetPresses(gamepad2);
    }

    @Override
    public void loop() {
        robot.look();
        if (Robot.circleWasPressed(this)) goTo(Step.WAIT);
        boolean aPressed = gamepad1.aWasPressed() && !gamepad1.start;      // START + A is for connecting a gamepad
        robot.setFeedSoon(step == Step.SHOOT || step == Step.SPIN_UP && inStep.seconds() > 3);       // so the trigger is already open when we start feeding

        switch (step) {
            case WAIT:
                robot.spin(0);
                robot.setFeedAnyway(false);
                pickUpTask();
                if (gamepad1.dpadUpWasPressed()) loaded = Math.min(4, loaded + 1);
                if (gamepad1.dpadDownWasPressed()) loaded = Math.max(1, loaded - 1);
                if (gamepad1.yWasPressed()) forgetRound();
                if (aPressed) {
                    robot.askIntake(Intake.Ask.OFF);
                    robot.balls.setOnBoard(loaded);
                    telemetry.speak("Shooting in three seconds. Stand clear.");
                    goTo(Step.SPIN_UP);
                }
                break;

            case SPIN_UP:
                robot.spin(inStep.seconds() > 3 ? shotAt : 0);     // time to step back
                if (!robot.now.wheelReady) sinceNotReady.reset();
                if (sinceNotReady.seconds() > 0.7) {
                    loops = 0;
                    shotsBefore = robot.balls.getShots();
                    goTo(Step.SHOOT);
                } else if (inStep.seconds() > 9) {
                    result = "The wheel never got up to speed. Run 2 Shooter Tuner.";
                    goTo(Step.WAIT);
                }
                break;

            case SHOOT:
                robot.setFeedAnyway(true);
                record();
                if (inStep.seconds() > SHOOT_SECONDS) {
                    finishRound();
                    goTo(Step.WAIT);
                }
                break;
        }
        robot.act();
        show();
    }

    private void pickUpTask() {
        boolean in = gamepad1.right_bumper;
        boolean out = gamepad1.left_bumper;
        robot.askIntake(out ? Intake.Ask.OUT : in ? Intake.Ask.IN : Intake.Ask.OFF);
        int count = robot.balls.getOnBoard();
        if (in && count > 0) loaded = Math.min(4, count);
    }

    private void record() {
        if (loops == MOST_LOOPS) return;
        lost[loops] = robot.shooter.getWheel().getLostRpm();
        seconds[loops] = robot.getDt();
        loops++;
    }

    private void finishRound() {
        int counted = robot.balls.getShots() - shotsBefore;
        rounds++;
        canForget = true;
        for (int i = 0; i < TRIES; i++) {
            rightThisRound[i] = replay(FIRST + i * STEP_SIZE) == loaded;
            if (rightThisRound[i]) right[i]++;
        }
        result = "Loaded " + loaded + ", counted " + counted + ". Lost " + String.format("%.0f", (lost[0] - lost[loops - 1]) / loaded)
                + " RPM for each ball.\n" + pickMiddle();
    }

    /** Run the counter again on the recording, as if RPM_PER_BALL had been this number. */
    private int replay(double rpmPerBall) {
        ShotCounter counter = new ShotCounter();
        counter.update(lost[0], false, seconds[0], rpmPerBall);
        int count = 0;
        for (int i = 1; i < loops; i++) {
            if (counter.update(lost[i], true, seconds[i], rpmPerBall)) count++;
        }
        return count;
    }

    /** Find the widest row of numbers that did best, and use the middle one. */
    private String pickMiddle() {
        int best = 0;
        // Only numbers we'd really use. With no balls at all, a very low number can still count some, from noise.
        for (int i = 0; i < TRIES; i++) if (FIRST + i * STEP_SIZE >= LOWEST) best = Math.max(best, right[i]);
        if (best == 0) return "No number counted this right. Did all " + loaded + " come out? If not, press Y (triangle) and do it again."
                // A heavy wheel hardly notices a light ball. More rounds won't help, so don't let them keep trying.
                + (rounds >= 3 ? "\nIf they did come out every time, this wheel hardly feels a ball, so the count will be off. It still shoots them all. "
                + "Go on to the next test, and fix the count with the D-pad in TeleOp." : "");

        int bestStart = 0;
        int bestLength = 0;
        for (int i = 0; i < TRIES; i++) {
            int length = 0;
            while (i + length < TRIES && right[i + length] == best) length++;
            if (length > bestLength && FIRST + (i + length - 1) * STEP_SIZE >= LOWEST) {
                bestStart = i;
                bestLength = length;
            }
            i += length;
        }
        double low = FIRST + bestStart * STEP_SIZE;
        double high = low + (bestLength - 1) * STEP_SIZE;
        Measured.put("Counting.AT_RPM", shotAt);
        Measured.set("Counting.RPM_PER_BALL", Math.max(LOWEST, Math.rint((low + high) / 2)));
        return String.format(java.util.Locale.US, "Anything from %.0f to %.0f gets %d of %d rounds right.\nRPM_PER_BALL = %.0f (saved)",
                low, high, best, rounds, Settings.Counting.RPM_PER_BALL);
    }

    private void forgetRound() {
        if (!canForget) return;
        canForget = false;
        for (int i = 0; i < TRIES; i++) {
            if (rightThisRound[i]) right[i]--;
            rightThisRound[i] = false;
        }
        rounds--;
        Measured.put("Counting.AT_RPM", speedBefore);
        Measured.set("Counting.RPM_PER_BALL", numberBefore);        // pickMiddle() saves a new one if the other rounds have one
        result = "Forgot that round. " + (rounds > 0 ? pickMiddle() : "");
    }

    private void goTo(Step next) {
        step = next;
        inStep.reset();
        sinceNotReady.reset();
    }

    private void show() {
        if (step == Step.WAIT) telemetry.addLine("Right bumper = pick up balls. Left bumper = push them out.");
        telemetry.addLine(step == Step.WAIT ? "BALLS IN IT: " + loaded + " (D-pad changes it). A (cross) = shoot. Y (triangle) = forget the last round."
                : step + "   B (circle) = stop");
        telemetry.addLine(result);
        telemetry.addData("Rounds", rounds + (rounds < 3 ? "   (do at least 3)" : ""));
        telemetry.addData("Wheel", "%.0f of %.0f RPM", robot.now.wheelRpm, robot.now.wheelTargetRpm);
        robot.showWarnings(telemetry);
    }

    @Override
    public void stop() {
        if (robot != null) robot.stop();
    }
}
