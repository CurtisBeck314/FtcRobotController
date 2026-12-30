package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.SmallFile;

import java.util.Locale;

/**
 * Shoots for the camera, all by itself. Every round it picks up four, says the wheel's speed out loud, and shoots them one by one,
 * with a different pause each time. The last two rounds are all four at once. The video then tells us how fast and how high a ball
 * goes at every wheel speed, and how much slower ball 2, 3 and 4 are when they're right behind each other.
 *
 * The pauses are never the same, so the computer can tell which ball in the video is which line in the robot's log.
 *
 * It remembers which round is next. So after a battery change, just start it again. Circle (B) stops everything, and then Cross (A)
 * pushes the balls out and does that round again. How it feeds: see OneBall.java.
 * The room at school is only high enough for 3000 RPM.
 */
@TeleOp(name = "Film Shots", group = "2 Tests")
public class FilmShots extends OneBall {
    private static final String FILE = "film-shots.txt";
    /** The wheel's speed in every round. */
    private static final double[] SPEEDS = {2000, 2250, 2500, 2750, 3000, 2500};
    /** From this round on (5 is the fifth one) all four at once. */
    private static final int FIRST_BURST = 5;
    /** Seconds from one ball to the next one. */
    private static final double[][] PAUSES = {{2.0, 3.5, 2.6}, {3.2, 2.2, 2.8}, {2.4, 3.0, 3.8}, {2.9, 2.1, 3.4}};
    private static final double HOURS = 14;

    private boolean again;          // this round already went wrong once
    private int shown;              // the round on the screen. After a round it stays there until the next one starts

    public FilmShots() {
        super("Film Shots", true);
    }

    @Override
    public void init() {
        super.init();
        double[] saved = SmallFile.load(FILE, 2);
        if (saved != null && saved[0] > 0 && saved[0] < SPEEDS.length && Math.abs(System.currentTimeMillis() - saved[1]) < HOURS * 3600e3) round = (int) saved[0];
        planRound();
    }

    @Override
    public void init_loop() {
        if (gamepad1.yWasPressed()) round = 0;
        planRound();
        if (round > 0) telemetry.addLine(String.format(Locale.US, "It goes on with round %d, %.0f RPM. Triangle (Y) = start over with round 1.", round + 1, rpm));
        telemetry.addLine("Is the camera on?");
        super.init_loop();
    }

    @Override
    public void start() {
        if (round == 0) SmallFile.delete(FILE);         // somebody pressed triangle, so really start over
        super.start();
    }

    @Override
    protected void planRound() {
        shown = Math.min(round, SPEEDS.length - 1);
        rpm = SPEEDS[shown];
    }

    @Override
    protected boolean isBurst() {
        return round + 1 >= FIRST_BURST;
    }

    @Override
    protected double secondsBefore(int ball) {
        return ball < 1 ? 0 : PAUSES[round % PAUSES.length][ball - 1];
    }

    @Override
    protected String getWarning() {
        return String.format(Locale.US, "%.0f. Shooting in three seconds. Stand clear.", rpm);
    }

    @Override
    protected boolean isRoundGood(int out) {
        if (out < 3 && !again) {
            again = true;
            return false;
        }
        again = false;
        if (canSaveLog()) SmallFile.save(FILE, round + 1, System.currentTimeMillis());
        return true;
    }

    private boolean canSaveLog() {
        for (String warning : robot.getWarnings()) if (warning.startsWith("Not saving the log")) return false;
        return true;
    }

    @Override
    protected String whyDone(int perfect) {
        // The film is only good together with the log
        if (!canSaveLog()) return "THE ROBOT CAN'T SAVE ITS LOG, so this film is no use. Tell Claude.";
        return round >= SPEEDS.length ? "All " + SPEEDS.length + " rounds are done." : null;
    }

    @Override
    protected void showProgress() {
        telemetry.addData("Round", "%d of %d, %.0f RPM, %s", shown + 1, SPEEDS.length, rpm, shown + 1 >= FIRST_BURST ? "all at once" : "one by one");
    }
}
