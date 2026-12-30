package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.Flywheel;
import org.firstinspires.ftc.teamcode.robot.Measured;
import org.firstinspires.ftc.teamcode.robot.Robot;

/**
 * Finds the shooter's numbers (KS, KV, KA, KP and COAST) by itself. Takes about 25 seconds.
 *
 * NO BALLS IN IT. HANDS, HAIR AND STRINGS AWAY FROM THE WHEEL.
 * (The trigger stays closed the whole time, so a ball that's still in the transfer can't get to the wheel.)
 *
 *   A   start
 *   B   stop
 *   X   go back to the old numbers
 *
 * How it works: it gives the wheel five powers, one after another, and waits each time until the speed settles.
 *   1. The settled speeds. Volts against RPM makes a straight line. Where it starts is KS, how steep it is is KV.
 *   2. The spin-ups. Whatever volts were left over after KS and KV went into speeding up the wheel. That's KA.
 *   3. The roll-down with no power. How much speed it loses every second is COAST.
 * Then it uses the new numbers to hold two speeds, and tells you how well that went.
 */
@TeleOp(name = "2 Shooter Tuner", group = "2 Tests")
public class ShooterTuner extends OpMode {
    enum Step { WAIT, ROLL_OUT, TRY_POWERS, SLOW_DOWN, HOLD, DONE }

    /** Always up, never down. On the way down the hub lets go of the motor (see WheelSpeed), so we'd learn nothing. */
    private static final double[] POWERS = {0.28, 0.36, 0.44, 0.52, 0.60};
    private static final double LONGEST_WAIT = 6;       // seconds for the speed to settle
    private static final double PEEK_SECONDS = 0.25;
    /** The speeds we really shoot at. */
    private static final double[] HOLD_RPM = {2500, 2900};
    private static final double HOLD_SECONDS = 3.0;

    private Robot robot;
    private Flywheel wheel;
    private Step step = Step.WAIT;
    private final ElapsedTime inStep = new ElapsedTime();
    private int number;                     // which power or which speed we're on
    private String result = "";
    private String holdResult = "";
    private double[] oldNumbers;

    // What we saw at each power, once the speed settled
    private final double[] volts = new double[POWERS.length];
    private final double[] rpm = new double[POWERS.length];
    private final double[] stillGaining = new double[POWERS.length];    // RPM per second. Nearly 0
    // What we saw while it was getting there
    private final double[] riseSeconds = new double[POWERS.length];
    private final double[] riseVoltSeconds = new double[POWERS.length];
    private final double[] riseTurns = new double[POWERS.length];
    private final double[] riseRpm = new double[POWERS.length];
    private double fitOff;                  // how far the settled points are from a straight line, in volts

    // The stretch we're timing right now
    private double stretchStart;
    private double stretchTicks;
    private double voltSeconds;
    private double lastTime;
    private double lastPower;
    private double peekTime;
    private double peekTicks;
    private double peekRpm;
    private double speedBefore;             // RPM when this power started
    private double firstHalfRpm;
    private boolean settled;

    // For measuring how fast it slows down by itself
    private double rollFrom;
    private double rollStart;

    // For measuring how well it holds a speed
    private double secondsToGetThere;
    private double ticksAtHalf;
    private double timeAtHalf;
    private double worst;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, "Shooter Tuner");
        robot.turret.leaveAlone();
        wheel = robot.shooter.getWheel();
        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("NO BALLS IN THE SHOOTER. Everybody clear of the wheel. Press PLAY, then A.");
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
        boolean a = gamepad1.aWasPressed() && !gamepad1.start;     // START + A is for connecting a gamepad
        if (a && (step == Step.WAIT || step == Step.DONE)) begin();
        if (Robot.circleWasPressed(this)) finish("Stopped.");
        if (gamepad1.xWasPressed()) putBack();

        switch (step) {
            case ROLL_OUT:
                // Still spinning from last time? The powers only go up, so wait until it's slower than the first one makes it.
                wheel.setTestPower(0);
                if (wheel.getHubRpm() < 500 && inStep.seconds() > 3) {
                    speedBefore = Math.max(0, wheel.getHubRpm());
                    goTo(Step.TRY_POWERS);
                    startStretch();
                }
                break;
            case TRY_POWERS:
                tryPowers();
                break;
            case SLOW_DOWN:
                slowDown();
                break;
            case HOLD:
                hold();
                break;
            default:
                wheel.setTestPower(0);
                robot.spin(0);
        }
        robot.act();
        show();
    }

    private void begin() {
        number = 0;
        result = "";
        holdResult = "";
        telemetry.speak("The wheel starts in three seconds. Stand clear.");
        goTo(Step.ROLL_OUT);
    }

    private void tryPowers() {
        wheel.setTestPower(POWERS[number]);
        // Stop early if something is clearly wrong. That beats a wrong answer.
        if (number == 0 && inStep.seconds() > 1.2) {
            if (wheel.isMissing()) {
                finish("There's no motor called \"" + Settings.Names.SHOOTER + "\". Fix the name in Settings.");
                return;
            }
            if (wheel.isEncoderDead() || Math.abs(wheel.getTicks() - stretchTicks) < Settings.Shooter.TICKS_PER_TURN && !settled) {
                finish("The encoder isn't moving. Is the wire plugged in? Is it on the motor named \""
                        + Settings.Names.SHOOTER + "\"? Is the wheel stuck?"
                        + (Settings.Names.SHOOTER_HELPER.isEmpty() ? "" : " Or do the two motors push against each other? Then flip "
                        + "SHOOTER_HELPER_REVERSED in Settings."));
                return;
            }
        }
        if (watchTheWheel()) {
            number++;
            boolean fastEnough = wheel.getHubRpm() > Settings.Shooter.MAX_RPM * 0.8;
            if (number == POWERS.length || (fastEnough && number >= 3)) workItOut();
            else startStretch();
        }
    }

    private void startStretch() {
        settled = false;
        peekRpm = Double.NaN;
        peekTime = stretchStart = lastTime = robot.now.time;
        peekTicks = stretchTicks = wheel.getTicks();
        voltSeconds = 0;
        inStep.reset();
    }

    /**
     * First the wheel speeds up, then we time it for one more second. Returns true when that's done. The speeds come from
     * the encoder's count, because the hub's own speed reading jumps around by 43 RPM.
     */
    private boolean watchTheWheel() {
        double time = robot.now.time;
        double ticks = wheel.getTicks();
        voltSeconds += lastPower * robot.now.batteryVolts * (time - lastTime);
        lastTime = time;
        lastPower = wheel.getPower();
        double seconds = time - stretchStart;

        if (!settled) {
            if (time - peekTime < PEEK_SECONDS) return false;
            double newRpm = rpmBetween(peekTicks, ticks, time - peekTime);
            double change = newRpm - peekRpm;
            peekRpm = newRpm;
            peekTime = time;
            peekTicks = ticks;
            if (!(Math.abs(change) < 40) && seconds < LONGEST_WAIT) return false;
            // Settled. Remember the spin-up.
            riseSeconds[number] = seconds;
            riseVoltSeconds[number] = voltSeconds;
            riseTurns[number] = (ticks - stretchTicks) / Settings.Shooter.TICKS_PER_TURN;
            riseRpm[number] = newRpm + change / 2 - speedBefore;
            settled = true;
            firstHalfRpm = Double.NaN;
            stretchStart = time;
            stretchTicks = ticks;
            voltSeconds = 0;
            return false;
        }

        if (Double.isNaN(firstHalfRpm) && seconds > 0.5) {
            firstHalfRpm = rpmBetween(stretchTicks, ticks, seconds);
            peekTime = time;
            peekTicks = ticks;
        }
        if (seconds < 1) return false;
        double secondHalfRpm = rpmBetween(peekTicks, ticks, time - peekTime);
        volts[number] = voltSeconds / seconds;
        rpm[number] = rpmBetween(stretchTicks, ticks, seconds);
        stillGaining[number] = (secondHalfRpm - firstHalfRpm) / 0.5;
        speedBefore = secondHalfRpm + stillGaining[number] * 0.25;
        return true;
    }

    private static double rpmBetween(double ticksBefore, double ticksAfter, double seconds) {
        return (ticksAfter - ticksBefore) / Settings.Shooter.TICKS_PER_TURN / seconds * 60;
    }

    /** {KS, KV, KA} from the points we collected. */
    private double[] solve(int points) {
        double kS = 0;
        double kV = 0;
        double kA = 0;
        // A heavy wheel never quite settles, so KA matters a bit for the line, and the line matters for KA. Going around a
        // few times gets both right.
        for (int round = 0; round < 10; round++) {
            // The straight line that fits best (least squares, the same thing a calculator does): volts = KS + KV * RPM
            double sumX = 0, sumY = 0, sumXX = 0, sumXY = 0;
            for (int i = 0; i < points; i++) {
                double y = volts[i] - kA * stillGaining[i];
                sumX += rpm[i];
                sumY += y;
                sumXX += rpm[i] * rpm[i];
                sumXY += rpm[i] * y;
            }
            kV = (points * sumXY - sumX * sumY) / (points * sumXX - sumX * sumX);
            kS = (sumY - kV * sumX) / points;

            double leftOver = 0;
            double gained = 0;
            for (int i = 0; i < points; i++) {
                leftOver += riseVoltSeconds[i] - kS * riseSeconds[i] - kV * riseTurns[i] * 60;
                gained += riseRpm[i];
            }
            kA = leftOver / gained;
        }
        double sum = 0;
        for (int i = 0; i < points; i++) {
            double off = volts[i] - kA * stillGaining[i] - kS - kV * rpm[i];
            sum += off * off;
        }
        fitOff = Math.sqrt(sum / points);
        return new double[]{kS, kV, kA};
    }

    private void workItOut() {
        double[] k = solve(number);
        if (!(k[1] > 0) || !(k[2] > 0) || !(fitOff < 0.3)) {
            finish("The numbers didn't make sense (off by " + text(fitOff, 2) + " volts). Is something rubbing, or was a ball in it? Try again.");
            return;
        }
        oldNumbers = new double[]{Settings.Shooter.KS, Settings.Shooter.KV, Settings.Shooter.KA, Settings.Shooter.KP, Settings.Shooter.COAST};
        use(new double[]{
                Math.max(0, k[0]), k[1], k[2],
                // Strong enough to win back lost speed in about 0.06 seconds. Much stronger and the wheel buzzes.
                Math.max(0.005, Math.min(0.06, k[2] / 0.06)),
                0});            // COAST comes next
        result = "The points are within " + text(fitOff, 2) + " volts of a straight line (under 0.1 is good). At 12 volts it would reach "
                + text((12 - k[0]) / k[1], 0) + " RPM.";
        // A free wheel needs less than 1 volt. If it was a ball, the numbers are wrong once the ball is gone.
        if (k[0] > 1.5) result += "\nIT TAKES " + text(k[0], 1) + " VOLTS JUST TO BEAT FRICTION. That's a lot. Is a ball touching the wheel, "
                + "or is something rubbing? Fix it and run this again.";
        wheel.setTestPower(Double.NaN);
        number = 0;
        rollFrom = Double.NaN;
        goTo(Step.SLOW_DOWN);
    }

    /** Let it roll until it's slower than the first speed we want to hold, and see how much speed it loses every second. */
    private void slowDown() {
        robot.spin(0);
        double rpmNow = wheel.getHubRpm();
        if (Double.isNaN(rollFrom) && inStep.seconds() > 0.3) {
            rollFrom = rpmNow;
            rollStart = robot.now.time;
        }
        double lost = rollFrom - rpmNow;
        // It has to lose at least 300 RPM, or we can't tell how fast it's slowing down.
        if ((rpmNow > HOLD_RPM[0] - 200 || !(lost > 300)) && inStep.seconds() < 15) return;
        if (lost > 300) Measured.put("Shooter.COAST", lost / (robot.now.time - rollStart));
        Measured.save();
        startHolding();
        goTo(Step.HOLD);
    }

    private void startHolding() {
        secondsToGetThere = Double.NaN;
        timeAtHalf = Double.NaN;
        worst = 0;
        inStep.reset();
    }

    /** Hold a real shooting speed with the new numbers, and grade it. */
    private void hold() {
        double target = HOLD_RPM[number];
        robot.spin(target);
        if (wheel.isEncoderDead()) {
            // Maybe it quit during the roll-down already. Then COAST is wrong, so don't keep it.
            Measured.set("Shooter.COAST", 0);
            finish("The encoder stopped counting. Check its wire and run this again.");
            return;
        }
        double time = inStep.seconds();
        if (Double.isNaN(secondsToGetThere) && time > 0.05 && wheel.isReady()) secondsToGetThere = time;
        if (time > HOLD_SECONDS / 2) {
            if (Double.isNaN(timeAtHalf)) {
                timeAtHalf = robot.now.time;
                ticksAtHalf = wheel.getTicks();
            }
            worst = Math.max(worst, Math.abs(wheel.getRpm() - target));
        }
        if (time < HOLD_SECONDS) return;

        // Counting turns over a second and a half is the most honest speed there is.
        double average = (wheel.getTicks() - ticksAtHalf) / Settings.Shooter.TICKS_PER_TURN / (robot.now.time - timeAtHalf) * 60;
        holdResult += "Asked for " + text(target, 0) + ", held " + text(average, 0) + ", never more than "
                + text(worst, 0) + " off. " + (Double.isNaN(secondsToGetThere) ? "Never got ready!"
                : "Took " + text(secondsToGetThere, 1) + " s.") + "\n";
        number++;
        if (number < HOLD_RPM.length) startHolding();
        else finish("DONE. These numbers are saved on the robot.");
    }

    private void finish(String why) {
        if (step == Step.WAIT) return;
        result = why + "\n" + result;
        goTo(Step.DONE);
    }

    private void putBack() {
        if (oldNumbers == null) return;
        goTo(Step.DONE);        // or a test that's still running would save its numbers over them
        use(oldNumbers);
        oldNumbers = null;
        result = "Went back to the old numbers.";
        holdResult = "";
    }

    private static void use(double[] k) {
        Measured.put("Shooter.KS", k[0]);
        Measured.put("Shooter.KV", k[1]);
        Measured.put("Shooter.KA", k[2]);
        Measured.put("Shooter.KP", k[3]);
        Measured.put("Shooter.COAST", k[4]);
        Measured.save();
    }

    private void goTo(Step next) {
        step = next;
        inStep.reset();
    }

    private void show() {
        telemetry.addLine(step == Step.WAIT || step == Step.DONE ? "A = start.  X = back to the old numbers."
                : "Running. B = stop.");
        if (step == Step.ROLL_OUT) telemetry.addLine("Waiting for the wheel to slow down first.");
        if (step == Step.TRY_POWERS) telemetry.addData("Trying power", "%.2f  (%d of %d)", POWERS[number], number + 1, POWERS.length);
        telemetry.addData("Wheel", "%.0f RPM (hub says %.0f), battery %.1f V", wheel.getRpm(), wheel.getHubRpm(), robot.now.batteryVolts);
        if (!result.isEmpty()) telemetry.addLine(result);
        if (!holdResult.isEmpty()) telemetry.addLine(holdResult);
        telemetry.addLine("KS = " + text(Settings.Shooter.KS, 3) + "\nKV = " + text(Settings.Shooter.KV, 6)
                + "\nKA = " + text(Settings.Shooter.KA, 6) + "\nKP = " + text(Settings.Shooter.KP, 4) + "\nCOAST = " + text(Settings.Shooter.COAST, 0));
        robot.showWarnings(telemetry);
    }

    private static String text(double number, int places) {
        return String.format(java.util.Locale.US, "%." + places + "f", number);
    }

    @Override
    public void stop() {
        if (robot == null) return;
        wheel.setTestPower(Double.NaN);
        robot.stop();
    }
}
