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

    /**
     * What the driver (or autonomous) is asking for. ANYWAY means keep pulling even if we count four. PUSH does that too, but at full
     * power and even if it's stuck. It's for pushing balls up into the shooter. (Full power, because at part power a stuck motor can make
     * the Expansion Hub stop answering.)
     */
    public enum Ask { OFF, IN, ANYWAY, PUSH, OUT }

    private final Motor motor;
    private final BallCounter counter = new BallCounter();
    private final ElapsedTime inState = new ElapsedTime();
    private final ElapsedTime settling = new ElapsedTime();     // it just started, or a hub just came back
    private final ElapsedTime sinceFull = new ElapsedTime();
    private final ElapsedTime sinceEncoderMoved = new ElapsedTime();
    private final ElapsedTime stuckTime = new ElapsedTime();
    private final ElapsedTime sinceBatteryJumped = new ElapsedTime();

    private State state = State.OFF;
    private boolean jammed;         // it got stuck, so it rests until the driver lets go
    private boolean noEncoder;
    private double lastTicks;
    private double speed;
    private double amps;
    private double slowAmps;
    private double slowSpeed;
    private double slowVolts = 12;
    private double push;            // how hard the balls push back, in amps
    private boolean startOver;      // forget the old numbers

    public Intake(HardwareMap hardwareMap, List<String> problems) {
        motor = new Motor(hardwareMap, Settings.Names.INTAKE, Settings.Names.INTAKE_REVERSED, false, problems);
    }

    /** Call once per loop. full is true when we already hold four. */
    public void update(Ask ask, boolean full) {
        State next = state;
        // CountCheck only counts ball four once it's all the way in and rubbing. But a bump gets counted when the ball is only
        // halfway under the intake wheels. So then keep pulling until it's past them, or ball four could fall back out.
        if (!full) sinceFull.reset();
        boolean lastOneIsIn = push > Settings.Counting.FULL_AMPS || !counter.isBallPassing()
                || sinceFull.seconds() > Settings.Intake.FINISH_SECONDS;
        boolean stopForFull = full && Settings.Switches.STOP_AT_FOUR && (lastOneIsIn || state != State.IN);
        switch (ask) {
            case OUT:
                next = State.OUT;
                break;
            case ANYWAY:
            case PUSH:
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
        // Stuck? That drains the battery and heats the motor. So it rests until the driver lets go, or says to push anyway.
        if (ask != Ask.IN && ask != Ask.ANYWAY) jammed = false;
        if (state != State.IN || ask == Ask.PUSH || amps < Settings.Intake.JAM_AMPS) stuckTime.reset();
        if (stuckTime.seconds() > Settings.Intake.JAM_SECONDS) jammed = true;
        if (jammed) next = State.OFF;

        if (next != state) {
            state = next;
            inState.reset();
            settling.reset();
            counter.restart();
        }
        switch (state) {
            case OFF:
                motor.setPower(0);
                break;
            case IN:
                motor.setPower(ask == Ask.PUSH ? 1 : Settings.Intake.IN_POWER);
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
     *
     * When the wheels start or stop hard, the battery jumps, and that still makes small bumps. So then it takes a bump twice
     * as big. That can miss ball two, and then it says 1 until ball three goes in. CountCheck finds all the other ones.
     */
    public boolean checkForBall(double dt, double volts) {
        slowVolts += (volts - slowVolts) * dt / (dt + 0.15);
        if (Math.abs(volts - slowVolts) > Settings.Counting.BATTERY_JUMP) sinceBatteryJumped.reset();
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
        // Smooth out the shaking. The hub tells us the speed 0.03 seconds later than the amps, so the amps get smoothed more to
        // line them up again.
        speed += (Math.abs(motor.getTicksPerSecond()) - speed) * dt / (dt + 0.02);
        amps += ((state == State.IN ? motor.getAmps() : 0) - amps) * dt / (dt + 0.05);
        slowAmps += (amps - slowAmps) * dt / (dt + 0.06);
        slowSpeed += (speed - slowSpeed) * dt / (dt + 0.06);
        double speedingUp = (speed - slowSpeed) / 0.06;
        push = slowAmps - Settings.Counting.AMPS_TO_SPEED_UP * speedingUp / 1000;

        // Every motor pulls a lot while it's starting, so that part doesn't count.
        if (!isSettled()) return false;
        double line = Settings.Counting.AMPS_PER_BALL * (sinceBatteryJumped.seconds() < 0.3 ? 2 : 1);
        return counter.update(push, line, dt);
    }

    private boolean isSettled() {
        return state == State.IN && settling.seconds() > Settings.Counting.INTAKE_START_SECONDS;
    }

    /**
     * It's pulling in and done speeding up, so getPush() means something. That takes 0.25 seconds. With no encoder wire we
     * can't tell how much of the amps was for speeding up, so wait longer.
     */
    public boolean isUpToSpeed() {
        return state == State.IN && settling.seconds() > (noEncoder ? 0.6 : 0.25);
    }

    /** Start looking again, once the numbers have settled. */
    public void hubWasSilent() {
        settling.reset();
        startOver = true;
        counter.restart();
    }

    /** Exactly this power, and nothing stops it. See Robot.runByHand(). */
    void runByHand(double power) {
        State next = power > 0 ? State.IN : power < 0 ? State.OUT : State.OFF;
        if (next != state) {
            state = next;
            inState.reset();
            settling.reset();
            counter.restart();
        }
        jammed = false;
        stuckTime.reset();
        motor.setPower(power);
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
