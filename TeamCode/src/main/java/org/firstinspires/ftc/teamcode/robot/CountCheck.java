package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;

/**
 * Works out how many balls are in the robot from how hard the two motors are working. No sensor needed.
 * From the real robot, Dec 29:
 *
 *                     the intake pulls     the transfer pulls
 *     no balls        1 amp                2 amps, it spins freely
 *     1 or 2 balls    1 amp                9 amps, ball one is stuck at the closed trigger
 *     3 balls         4 amps, they rub     the same
 *     4 balls         6 amps               the same
 *
 * The only thing that can't tell is one ball from two. For that we count the bump each ball makes when it goes in
 * (BallCounter). Hard driving can fake a bump, but it can't fake these for long.
 *
 * It only works while we're picking up. While balls are going out, or with Settings.Switches.COUNT_CHECK off, every bump is
 * a ball. biobuzz_counter does all this the same way, in checkCount().
 */
public final class CountCheck {
    private final ElapsedTime sinceBall = new ElapsedTime();
    private final ElapsedTime transferFreeTime = new ElapsedTime();
    private final ElapsedTime intakeFreeTime = new ElapsedTime();
    private final ElapsedTime rubbingTime = new ElapsedTime();
    private final ElapsedTime fullTime = new ElapsedTime();

    /**
     * Call once per loop.
     *
     * @param count how many we thought we had
     * @param bump  the intake just felt a bump
     * @return how many there really are
     */
    public int check(int count, boolean bump, Intake intake, Transfer transfer) {
        double push = intake.getPush();
        boolean on = Settings.Switches.COUNT_CHECK && intake.isUpToSpeed() && transfer.getState() == Transfer.State.PICKUP;
        boolean rubbing = push > Settings.Counting.RUBBING_AMPS;
        if (!on || !transfer.isSpinningFreely()) transferFreeTime.reset();
        if (!on || rubbing) intakeFreeTime.reset();
        if (!on || !rubbing) rubbingTime.reset();
        if (!on || push < Settings.Counting.FULL_AMPS) fullTime.reset();
        if (!on) return bump ? count + 1 : count;

        // The transfer pushes ball one up against the closed trigger and gets stuck. If it still spins freely, there's no ball.
        int real = count;
        if (bump && real < 2) real++;
        if (transfer.hasBallAtTrigger()) real = Math.max(real, 1);
        if (real > count) sinceBall.reset();
        double reachesTrigger = Settings.Transfer.REACHES_TRIGGER_SECONDS;
        if (transferFreeTime.seconds() > reachesTrigger && sinceBall.seconds() > reachesTrigger) real = 0;

        // Balls one and two don't touch the intake once they're in. Ball three rubs on it, and ball four rubs a lot more.
        // So ball four only counts once it's all the way in.
        double sure = Settings.Counting.SURE_SECONDS;
        if (intakeFreeTime.seconds() > 2 * sure) real = Math.min(real, 2);
        if (rubbingTime.seconds() > sure && real < 3) {
            real = 3;
            fullTime.reset();
        }
        if (fullTime.seconds() > sure) real = Math.max(real, 4);
        return real;
    }
}
