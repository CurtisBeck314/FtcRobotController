package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;

import java.util.List;

/**
 * The front intake. It pulls balls in, counts them, and stops at four.
 *
 * States:
 *   OFF   stopped
 *   IN    pulling balls in
 *   SPIT  just got the fourth ball, so it runs backwards for a moment to push out any extra
 *   OUT   the driver is pushing balls out
 */
public final class Intake {
    public enum State { OFF, IN, SPIT, OUT }

    /** What the driver (or autonomous) is asking for. ANYWAY means keep pulling even if we count four. */
    public enum Ask { OFF, IN, ANYWAY, OUT }

    private final Motor motor;
    private final BallCounter counter = new BallCounter();
    private final ElapsedTime inState = new ElapsedTime();
    private final ElapsedTime sinceFull = new ElapsedTime();
    private final ElapsedTime sinceEncoderMoved = new ElapsedTime();

    private State state = State.OFF;
    private boolean noEncoder;
    private double lastTicks;
    private double normalSpeed;     // how fast it runs with no ball in it on 12 volts, ticks per second. 0 until we've seen it run
    private boolean startedUp;      // true once it's up to speed after being turned on
    private boolean fromStop;       // it was standing still when it got turned on
    private double quickestStart;   // seconds to get up to speed with no ball in the way
    private double slowFor;         // seconds it's been slowed down without a break
    private double volts = 12;      // the battery a moment ago
    private double normalAmps;
    private double speed;
    private double amps;
    private double dip;

    public Intake(HardwareMap hardwareMap, List<String> problems) {
        motor = new Motor(hardwareMap, Settings.Names.INTAKE, Settings.Names.INTAKE_REVERSED, false, problems);
        // What the last program learned about our own intake is still true.
        normalSpeed = MatchMemory.intakeNormalSpeed;
        quickestStart = MatchMemory.intakeQuickestStart;
    }

    /** Call once per loop. full is true when we already hold four. */
    public void update(Ask ask, boolean full) {
        State next = state;
        // We count a ball when it's halfway under the intake wheels. So keep pulling until it's past them. If we stopped or
        // spat right away, we'd push ball four back out.
        if (!full) sinceFull.reset();
        boolean lastOneIsIn = !counter.isBallPassing() || sinceFull.seconds() > Settings.Intake.FINISH_SECONDS;
        boolean stopForFull = full && Settings.Switches.STOP_AT_FOUR && (lastOneIsIn || state != State.IN);
        switch (ask) {
            case OUT:
                next = State.OUT;
                break;
            case ANYWAY:
                next = State.IN;
                break;
            case IN:
                if (!stopForFull) next = State.IN;
                else if (state == State.IN) next = Settings.Switches.SPIT_EXTRAS ? State.SPIT : State.OFF;
                else if (state != State.SPIT || inState.seconds() > Settings.Intake.SPIT_SECONDS) next = State.OFF;
                break;
            case OFF:
                // Let a spit finish even if the driver lets go.
                if (state != State.SPIT || inState.seconds() > Settings.Intake.SPIT_SECONDS) next = State.OFF;
                break;
        }
        if (next != state) {
            state = next;
            inState.reset();
            startedUp = false;
            fromStop = speed < 0.1 * Math.max(1, normalSpeed);
            counter.restart();
        }
        switch (state) {
            case OFF:
                motor.setPower(0);
                break;
            case IN:
                motor.setPower(Settings.Intake.IN_POWER);
                break;
            case SPIT:
                motor.setPower(Settings.Intake.SPIT_POWER);
                break;
            case OUT:
                motor.setPower(Settings.Intake.OUT_POWER);
                break;
        }
    }

    /**
     * Returns true on the loop where a new ball is noticed. A ball makes the intake slow down, and
     * makes the motor pull more current. We use the speed if the encoder is plugged in, because
     * it's free to read. Otherwise we use the current.
     *
     * Driving hard pulls the battery down, and that slows the intake too. So we work out how fast it would be going
     * on 12 volts, or four hard turns would look like four balls.
     */
    public boolean checkForBall(double dt, double batteryVolts) {
        double ticks = motor.getTicks();
        if (ticks != lastTicks || state != State.IN) sinceEncoderMoved.reset();
        if (ticks != lastTicks) noEncoder = false;
        else if (sinceEncoderMoved.seconds() > 0.25) noEncoder = true;
        lastTicks = ticks;

        double mix = Math.min(1, dt / 0.025);
        speed += (Math.abs(motor.getTicksPerSecond()) - speed) * mix;
        volts += (batteryVolts - volts) * Math.min(1, dt / 0.15);   // the intake takes a moment to follow the battery
        dip = 0;
        if (state != State.IN) {
            amps = 0;
            return false;
        }
        if (noEncoder) amps += (motor.getAmps() - amps) * mix;

        double at12 = speed * 12 / volts;
        if (!startedUp) return checkForBallWhileStarting(at12);
        if (noEncoder) {
            if (!counter.isBallPassing()) normalAmps += (amps - normalAmps) * Math.min(1, dt / 1.0);
            dip = amps - normalAmps;
            return counter.update(-dip, Settings.Counting.INTAKE_AMPS_DROP, Settings.Counting.INTAKE_AMPS_RISE);
        }
        if (normalSpeed < at12) normalSpeed = at12;             // it was still speeding up
        // Between two balls it's still slowed down. That isn't normal, so don't learn from it.
        else if (!counter.isBallPassing() && at12 > 0.85 * normalSpeed) normalSpeed += (at12 - normalSpeed) * Math.min(1, dt / 1.0);
        slowFor = counter.isBallPassing() ? slowFor + dt : 0;
        if (slowFor > 1.0 && at12 > 0.6 * normalSpeed) {
            // No ball takes that long. The intake just runs slower than it used to, so this is normal now. Without this,
            // it would count a ball that isn't there every time it's turned on.
            normalSpeed = at12;
            counter.restart();
        }
        if (normalSpeed < 1) return false;
        MatchMemory.intakeNormalSpeed = normalSpeed;
        dip = 1 - at12 / normalSpeed;
        return counter.update(-dip, Settings.Counting.INTAKE_DROP, Settings.Counting.INTAKE_RISE);
    }

    /**
     * The motor is always slow and pulls hard while it's starting, so a dip means nothing yet. But if a ball
     * is already sitting at the intake, getting up to speed takes a lot longer than usual. Without this we'd
     * miss that ball, and then we'd pick up a fifth one.
     */
    private boolean checkForBallWhileStarting(double at12) {
        double time = inState.seconds();
        if (!noEncoder && normalSpeed > 0) {
            if (at12 > 0.92 * normalSpeed) {
                startedUp = true;
                if (fromStop && (quickestStart == 0 || time < quickestStart)) quickestStart = time;
                MatchMemory.intakeQuickestStart = quickestStart;
                return false;
            }
            if (fromStop && quickestStart > 0 && Settings.Counting.SLOW_START > 0 && time > quickestStart * Settings.Counting.SLOW_START) {
                startedUp = true;
                counter.startWithBall();
                return true;
            }
        }
        if (time < Settings.Counting.INTAKE_START_SECONDS) {
            normalAmps = amps;
            return false;
        }
        startedUp = true;
        if (normalSpeed == 0) normalSpeed = at12;
        return false;
    }

    /** Off right now, even in the middle of a spit. */
    public void stop() {
        state = State.OFF;
        motor.setPower(0);
    }

    public State getState() {
        return state;
    }

    public double getPower() {
        return motor.getPower();
    }

    /** Ticks per second. */
    public double getSpeed() {
        return speed;
    }

    /** Only read when the encoder isn't plugged in. Otherwise 0. */
    public double getAmps() {
        return noEncoder ? amps : 0;
    }

    /** How much slower than normal (0.2 is 20%), or how many amps above normal if there's no encoder. */
    public double getDip() {
        return dip;
    }

    public boolean isUsingCurrent() {
        return noEncoder;
    }
}
