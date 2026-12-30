package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;

/**
 * Holds one wheel at an exact speed.
 *
 * The voltage it gives the motor is three parts added together:
 *   1. The guess: KS (to beat friction) + KV * speed. This does about 95% of the work.
 *   2. The correction: KP * how far off we are. This brings the speed back after a shot.
 *   3. The trim: the guess is never perfect, so this slowly learns how many volts it's off by.
 * Then we divide by the battery voltage. That's what makes it act the same on a full battery and
 * a tired one, which plain power can't do.
 */
public final class Flywheel {
    /** If the trim gets bigger than this many volts, the guess is just wrong and needs tuning. */
    private static final double MOST_TRIM = 1.0;
    /** The other encoder counted this much more than ours, so ours isn't working. */
    private static final double SWITCH_TICKS = 20;
    /**
     * Something holds the wheel, like a ball that's stuck in it: it pushes hard, one motor pulls this many amps, and the wheel still
     * doesn't turn after STUCK_SECONDS. (A wheel that turns is under this many amps after 0.2 seconds.) Then the motors rest for
     * REST_SECONDS and try again, because motors that push and can't turn get hot, and at part power they make the hub stop answering.
     */
    private static final double STUCK_AMPS = 6;
    private static final double STUCK_SECONDS = 0.3;
    private static final double REST_SECONDS = 1.0;

    private final Motor motor;
    private final Motor helper;
    private Motor encoder;          // the motor whose encoder we go by. Both turn the same wheel, so either one will do
    private final WheelSpeed speed = new WheelSpeed();
    private final ElapsedTime sinceEncoderMoved = new ElapsedTime();

    private double targetRpm;
    private double rpm;
    private double plainRpm;        // how fast it should be going, without asking the encoder
    private double hubRpm;
    private double power;
    private double trim;
    private double lastTicks;
    private double otherTicks;
    private double otherMoved;      // how much more the other encoder counted than ours
    private boolean started;
    private double turned;          // how far the wheel has turned, in ticks
    private boolean encoderDead;
    private final ElapsedTime sinceNotStuck = new ElapsedTime();
    private final ElapsedTime sinceStuck = new ElapsedTime();
    private boolean stuck;
    private double testPower = Double.NaN;
    private final ElapsedTime sincePushed = new ElapsedTime();
    private double burstFrom;
    private boolean moreComing;     // the intake just started to push balls up

    /** @param helper a second motor on the same wheel, which gets the same power as the first one. Can be null. */
    public Flywheel(Motor motor, Motor helper) {
        this.motor = motor;
        this.helper = helper;
        encoder = motor;
    }

    public void setTarget(double newRpm) {
        targetRpm = Math.max(0, Math.min(Settings.Shooter.MAX_RPM, newRpm));
    }

    /** Call once per loop. dt is how many seconds since the last call. */
    public void update(double dt, double batteryVolts) {
        if (Double.isNaN(trim)) trim = 0;               // from a silly number on the live page (see WheelSpeed)
        if (Double.isNaN(plainRpm)) plainRpm = 0;
        useTheOneThatWorks();
        double ticks = encoder.getTicks();
        // This wheel only ever turns one way. So if the encoder counts down, it's just wired the other way around, and we
        // drop the minus sign. Without this, the robot would think the wheel is too slow and give it full power.
        turned += Math.abs(ticks - lastTicks);
        hubRpm = Math.abs(encoder.getTicksPerSecond()) / Settings.Shooter.TICKS_PER_TURN * 60;
        // The trim is how much more push it really takes than our numbers say. That's the same as more friction.
        // If nobody measured COAST, friction says about how fast it slows down by itself. A trim below 0 doesn't mean less friction.
        double coast = Settings.Shooter.COAST > 0 ? Settings.Shooter.COAST
                : (Settings.Shooter.KS + Math.max(0, trim)) / Settings.Shooter.KA;
        rpm = speed.update(hubRpm, power * batteryVolts, dt,
                Settings.Shooter.KS + trim, Settings.Shooter.KV, Settings.Shooter.KA, coast, Settings.Shooter.SMOOTH);
        guessPlainSpeed(dt, power * batteryVolts);

        // If we push hard for half a second and the encoder never moves, the encoder is unplugged.
        if (ticks != lastTicks || power < 0.2) sinceEncoderMoved.reset();
        if (ticks != lastTicks) encoderDead = false;
        else if (sinceEncoderMoved.seconds() > 0.5) encoderDead = true;
        lastTicks = ticks;

        lookForStuckWheel();
        motor.setPower(isResting() ? 0 : choosePower(batteryVolts));
        power = motor.getPower();
        if (helper != null) helper.setPower(power);
    }

    private void lookForStuckWheel() {
        if (hubRpm > 300) stuck = false;
        if (hubRpm > 300 || power < 0.2 || motor.getAmps() < STUCK_AMPS) {
            sinceNotStuck.reset();
        } else if (sinceNotStuck.seconds() > STUCK_SECONDS) {
            stuck = true;
            sinceStuck.reset();
            sinceNotStuck.reset();
            plainRpm = 0;
        }
    }

    private boolean isResting() {
        return stuck && sinceStuck.seconds() < REST_SECONDS;
    }

    /** Something holds the wheel, so it can't turn. It tries again every second. */
    public boolean isStuck() {
        return stuck && targetRpm > 50 && sinceStuck.seconds() < REST_SECONDS + 1;
    }

    /** Both encoders are on the same wheel, so they count the same. If the other one counts more, our wire is loose or out. So go by the other one. */
    private void useTheOneThatWorks() {
        if (!started) lastTicks = encoder.getTicks();       // what's left from the last program doesn't count
        if (helper == null) {
            started = true;
            return;
        }
        Motor other = encoder == motor ? helper : motor;
        double now = other.getTicks();
        if (!started) otherTicks = now;
        started = true;
        double extra = Math.abs(now - otherTicks) - Math.abs(encoder.getTicks() - lastTicks);
        otherTicks = now;
        if (Math.abs(extra) < 2000) otherMoved = Math.max(0, otherMoved + extra);   // more than that is a hub that didn't answer
        if (otherMoved < SWITCH_TICKS) return;
        otherTicks = encoder.getTicks();
        encoder = other;
        lastTicks = now;
        turned += otherMoved;       // what we missed
        otherMoved = 0;
        sinceEncoderMoved.reset();
        encoderDead = false;
    }

    /**
     * If the wheel keeps losing speed and it isn't balls, our numbers must be a bit off.
     * (Lost speed) times KA is how many volts it would take to make up for it.
     * Only learn when we're close to the target. During a spin-up it would learn the wrong thing.
     *
     * @param lostRpm speed lost since the last loop that wasn't a ball (see ShotCounter)
     */
    public void learnTrim(double lostRpm) {
        boolean steady = Math.abs(targetRpm - rpm) < 200 && power > 0 && power < 1;
        if (!steady) return;
        trim -= lostRpm * Settings.Shooter.KA / Settings.Shooter.TRIM_SECONDS;
        trim = Math.max(-MOST_TRIM, Math.min(MOST_TRIM, trim));
    }

    /** From the voltage alone, how fast should the wheel be by now? This is for when the encoder can't tell us. */
    private void guessPlainSpeed(double dt, double volts) {
        plainRpm += dt * WheelSpeed.speedUp(plainRpm, volts, Settings.Shooter.KS, Settings.Shooter.KV, Settings.Shooter.KA, Settings.Shooter.COAST);
        plainRpm = Math.max(0, plainRpm);
    }

    /** A ball just took a bite out of the speed. Plain power can't feel that, so tell it, and it pushes harder for a moment. */
    public void ballWentThrough(double rpmLost) {
        plainRpm = Math.max(0, plainRpm - rpmLost);
    }

    /** More balls come up in this many seconds, right behind each other. See Settings.Shooter.BURST_VOLTS. */
    public void ballsAreComing(double inSeconds) {
        if (moreComing) return;
        sincePushed.reset();
        burstFrom = inSeconds;
        moreComing = true;
    }

    private double getBurstVolts() {
        double seconds = sincePushed.seconds() - burstFrom;
        if (seconds > Settings.Shooter.BURST_FOR) moreComing = false;
        return moreComing && seconds > 0 ? Settings.Shooter.BURST_VOLTS : 0;
    }

    /** Plain power, no speed control. Only for "2 Shooter Tuner". NaN goes back to normal. */
    public void setTestPower(double testPower) {
        this.testPower = testPower;
    }

    private double choosePower(double batteryVolts) {
        if (!Double.isNaN(testPower)) return testPower;
        if (targetRpm < 50) {
            trim = 0;
            return 0;
        }
        double guess = Settings.Shooter.KS + Settings.Shooter.KV * targetRpm;
        // With the speed control off, or a dead encoder, go by how fast it should be instead of how fast it is.
        double error = targetRpm - getBestGuess();
        double want = guess + (isControllingSpeed() ? trim : 0) + Settings.Shooter.KP * error + getBurstVolts();
        // Never brake the wheel. It wastes battery, and it slows down by itself.
        return Math.max(0, Math.min(1, want / Math.max(8, batteryVolts)));
    }

    /** True when the wheel is close enough to the target to shoot. */
    public boolean isReady() {
        if (targetRpm < 50) return false;
        return Math.abs(targetRpm - getBestGuess()) < Settings.Shooter.READY_RPM;
    }

    /** False when the switch is off or the encoder died, so we're only using plain power. */
    public boolean isControllingSpeed() {
        return Settings.Switches.SHOOTER_SPEED_CONTROL && !encoderDead;
    }

    public boolean isEncoderDead() {
        return encoderDead;
    }

    /** The first shooter motor's encoder doesn't work, so we're going by the second one's. */
    public boolean isUsingOtherEncoder() {
        return encoder != motor;
    }

    public double getTarget() {
        return targetRpm;
    }

    /** The speed from the encoder, or if that's dead or switched off, how fast it should be going by now. */
    public double getBestGuess() {
        return isControllingSpeed() ? rpm : plainRpm;
    }

    /** Our best estimate of the speed. */
    public double getRpm() {
        return rpm;
    }

    /** How far the wheel has turned, in ticks. It only goes up, whichever way the encoder is wired. */
    public double getTicks() {
        return turned;
    }

    /** The hub's own reading, which is late and jumpy. Good for checking ours. */
    public double getHubRpm() {
        return hubRpm;
    }

    /** Speed lost to balls (and to anything else we can't explain), added up. See WheelSpeed. */
    public double getLostRpm() {
        return speed.getLostRpm();
    }

    public double getTrim() {
        return trim;
    }

    public double getPower() {
        return power;
    }

    public double getAmps() {
        return motor.getAmps();
    }

    public boolean isMissing() {
        return motor.isMissing();
    }
}
