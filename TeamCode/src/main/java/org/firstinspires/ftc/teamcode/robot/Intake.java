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
    private final ElapsedTime settling = new ElapsedTime();     // it just started, or a hub just came back
    private final ElapsedTime sinceFull = new ElapsedTime();
    private final ElapsedTime sinceEncoderMoved = new ElapsedTime();
    private final ElapsedTime stuckTime = new ElapsedTime();

    private State state = State.OFF;
    private boolean jammed;         // it got stuck, so it rests until the driver lets go
    private boolean noEncoder;
    private double lastTicks;
    private double speed;
    private double amps;
    private double slowAmps;
    private double slowSpeed;
    private double push;            // how hard the balls push back, in amps
    private double normalPush;      // the same with no ball in it. 0 until we've seen it run
    private boolean startedUp;      // true once it's done starting
    private boolean startOver;      // forget the old numbers

    public Intake(HardwareMap hardwareMap, List<String> problems) {
        motor = new Motor(hardwareMap, Settings.Names.INTAKE, Settings.Names.INTAKE_REVERSED, false, problems);
        // What the last program learned about our own intake is still true.
        normalPush = MatchMemory.intakeNormalPush;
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
        // Stuck? That drains the battery and heats the motor. So it rests until the driver lets go, or says to keep
        // going anyway.
        if (ask != Ask.IN) jammed = false;
        if (state != State.IN || ask == Ask.ANYWAY || amps < Settings.Intake.JAM_AMPS) stuckTime.reset();
        if (stuckTime.seconds() > Settings.Intake.JAM_SECONDS) jammed = true;
        if (jammed) next = State.OFF;

        if (next != state) {
            state = next;
            inState.reset();
            settling.reset();
            startedUp = false;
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
     * Returns true on the loop where a new ball is noticed.
     *
     * A motor pulls amps for two reasons: to push a ball, and to speed itself up. Driving hard drains the battery, and
     * then the intake slows down and speeds up again with no ball there. The encoder tells us how much of the amps that
     * was. Take it off, and what's left is the balls. With no encoder wire the speed is 0, so nothing gets taken off, and
     * then hard driving can look like a ball.
     */
    public boolean checkForBall(double dt) {
        double ticks = motor.getTicks();
        if (ticks != lastTicks || state != State.IN) sinceEncoderMoved.reset();
        if (ticks != lastTicks) noEncoder = false;
        else if (sinceEncoderMoved.seconds() > 0.25) noEncoder = true;
        lastTicks = ticks;

        if (startOver) {
            startOver = false;
            speed = slowSpeed = Math.abs(motor.getTicksPerSecond());
            amps = slowAmps = state == State.IN ? motor.getAmps() : 0;
        }
        // Smooth out the shaking.
        speed += (Math.abs(motor.getTicksPerSecond()) - speed) * dt / (dt + 0.02);
        amps += ((state == State.IN ? motor.getAmps() : 0) - amps) * dt / (dt + 0.02);
        slowAmps += (amps - slowAmps) * dt / (dt + 0.04);
        slowSpeed += (speed - slowSpeed) * dt / (dt + 0.04);
        double speedingUp = (speed - slowSpeed) / 0.04;
        push = slowAmps - Settings.Counting.AMPS_TO_SPEED_UP * speedingUp / 1000;

        // Every motor pulls a lot while it's starting, so that part doesn't count.
        if (state != State.IN || settling.seconds() < Settings.Counting.INTAKE_START_SECONDS) return false;
        if (!startedUp) {
            startedUp = true;
            // Was a ball already sitting there when it started? Then it's pushing harder than it normally does.
            if (normalPush > 0 && push - normalPush > Settings.Counting.AMPS_PER_BALL) {
                counter.startWithBall(push);
                return true;
            }
        }
        boolean ball = counter.update(push, Settings.Counting.AMPS_PER_BALL, dt);
        if (!counter.isBallPassing()) normalPush += (push - normalPush) * (normalPush == 0 ? 1 : Math.min(1, dt));
        MatchMemory.intakeNormalPush = normalPush;
        return ball;
    }

    /** Start looking again, once the numbers have settled. */
    public void hubWasSilent() {
        settling.reset();
        startOver = true;
        counter.restart();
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

    public double getAmps() {
        return amps;
    }

    /** How hard the balls push back, in amps. About 1 with no ball. */
    public double getPush() {
        return push;
    }

    /** How big the last bump was, in amps. */
    public double getBump() {
        return counter.getBump();
    }

    /** It got stuck, and it's resting until the driver lets go. */
    public boolean isJammed() {
        return jammed;
    }

    public boolean hasNoEncoder() {
        return noEncoder;
    }
}
