package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;

import java.util.List;

/**
 * Carries balls from the intake up into the shooter. The trigger sits between this and the wheel, so PICKUP is only for
 * when it's closed, and FEED is only for when it's open. Robot.act() takes care of that.
 *
 * While picking up, the first ball goes up until it hits the closed trigger, and then the motor can't turn. At full power it
 * still pulled 11 amps that way on the real robot (Dec 29), ten times what the intake needs, and that slowed the intake down.
 * So then it turns off and brakes, and the ball stays there until the trigger opens.
 *
 * Don't make it push gently instead. At 0.3 the stuck motor made the Expansion Hub stop answering, for up to 1.2 seconds at
 * a time, and the whole robot froze.
 */
public final class Transfer {
    public enum State { OFF, PICKUP, FEED, OUT }

    private final Motor motor;
    private final ElapsedTime stuckTime = new ElapsedTime();
    private final ElapsedTime sinceAmps = new ElapsedTime();
    private State state = State.OFF;
    private boolean ballAtTrigger;
    private double amps;
    private double batteryVolts = 12;

    // The encoder. Its wire is in another motor's socket (see Settings.Names.TRANSFER_ENCODER), and we only ever read that one.
    private final DcMotorEx otherSocket;
    private final ElapsedTime sinceLook = new ElapsedTime();
    private double ticks = Double.NaN;
    private double speed;
    private double fastest;
    private boolean encoderWorks;
    private final ElapsedTime sinceTurned = new ElapsedTime();      // or it's off, and then it doesn't have to turn

    // Only for reloading, see startReload()
    private boolean reloading;
    private final ElapsedTime sinceStart = new ElapsedTime();
    private int hardLoops;
    private boolean wireLoose;              // its wire comes and goes, so don't believe it anymore

    public Transfer(HardwareMap hardwareMap, List<String> problems) {
        motor = new Motor(hardwareMap, Settings.Names.TRANSFER, Settings.Names.TRANSFER_REVERSED, false, problems);
        String socket = Settings.Names.TRANSFER_ENCODER;
        otherSocket = socket.isEmpty() ? null : hardwareMap.tryGet(DcMotorEx.class, socket);
    }

    /** Call once per loop. */
    public void update() {
        readEncoder();
        if (state == State.FEED || state == State.OUT) ballAtTrigger = false;
        boolean running = state == State.PICKUP && !ballAtTrigger;
        // Reading the amps takes 2 ms, so only when we need them, and not every loop.
        if (!running) sinceStart.reset();
        if (running && (reloading || sinceAmps.seconds() > 0.04)) {
            sinceAmps.reset();
            amps = motor.getAmps();
            if (reloading && isPushingHard()) ballAtTrigger = true;
            // Turning freely it was never over 3.3 amps on the real robot, and 7 or more with a ball at the trigger. So one look is enough.
            // Any longer, and the balls behind it can push it right through.
            if (sinceStart.seconds() > 0.15 && amps > Settings.Transfer.STUCK_AMPS) ballAtTrigger = true;
        }
        if (!running) amps = 0;
        if (amps < Settings.Transfer.STUCK_AMPS) stuckTime.reset();
        if (stuckTime.seconds() > 0.1) ballAtTrigger = true;
    }

    /**
     * Only for "One Ball". While it reloads, it stops at the very first sign of a ball, not after 0.1 seconds of being stuck. On the
     * real robot (Dec 29) the intake and the transfer together pushed a ball right through the closed trigger, 0.05 seconds after
     * it got there.
     */
    public void startReload() {
        reloading = true;
        ballAtTrigger = false;
        hardLoops = 0;
        sinceStart.reset();
    }

    public void stopReload() {
        reloading = false;
    }

    /** On the real robot it was under 3.1 amps once it was turning, 5 while it squeezed a ball, and over 9 when it was stuck. */
    private boolean isPushingHard() {
        if (sinceStart.seconds() < 0.1) return false;       // every motor pulls a lot while it starts
        hardLoops = amps > 4.5 ? hardLoops + 1 : 0;
        boolean stopped = encoderWorks && Math.abs(speed) < 0.25 * fastest && amps > 3.3;       // with less it's turning, and the wire is loose
        return amps > Settings.Transfer.STUCK_AMPS || hardLoops >= 2 || stopped;
    }

    private void readEncoder() {
        double now = motor.getTicks() + (otherSocket == null ? 0 : otherSocket.getCurrentPosition());
        double seconds = sinceLook.seconds();
        sinceLook.reset();
        if (!Double.isNaN(ticks) && seconds > 0.004) speed = (now - ticks) / seconds;
        if (now != ticks || motor.getPower() == 0) sinceTurned.reset();
        else if (sinceTurned.seconds() > 0.25) wireLoose = true;        // or it's stuck, but One Ball works without it too
        ticks = now;
        if (wireLoose) encoderWorks = false;
        if (state == State.OFF || Math.abs(speed) < 200 || Math.abs(speed) > 5000) return;      // it never gets over 3100. More is a hub that was late
        encoderWorks = !wireLoose;
        fastest += Math.max(0, Math.abs(speed) - fastest) * 0.3;
    }

    /** False until it has seen the encoder count while the transfer was on. */
    public boolean hasEncoder() {
        return encoderWorks;
    }

    /** Where the encoder is. It can count up or down when a ball goes up, because the wire is in another motor's socket. */
    public double getTicks() {
        return Double.isNaN(ticks) ? 0 : ticks;
    }

    /** We stopped shooting with balls left, so the next one is already up there. Pushing now could squeeze it through the closed trigger. */
    public void ballStaysAtTrigger() {
        ballAtTrigger = true;
    }

    /** All the balls are out, so there's nothing at the trigger. */
    public void robotIsEmpty() {
        ballAtTrigger = false;
    }

    /** Exactly this, nothing else. Only full power or off, because a stuck motor at part power freezes the hub. */
    void runByHand(double power, boolean triggerOpen) {
        state = power > 0 ? triggerOpen ? State.FEED : State.PICKUP : power < 0 ? State.OUT : State.OFF;
        motor.setPower(Math.signum(power));
    }

    /** Only for FEED_VOLTS. */
    public void setBattery(double volts) {
        batteryVolts = volts;
    }

    public void setState(State newState) {
        state = newState;
        switch (state) {
            case OFF:
                motor.setPower(0);
                break;
            case PICKUP:
                motor.setPower(ballAtTrigger ? Settings.Transfer.HOLD_POWER : Settings.Transfer.PICKUP_POWER);
                break;
            case FEED:
                double volts = Settings.Transfer.FEED_VOLTS;
                motor.setPower(volts > 0 ? Math.min(1, volts / Math.max(8, batteryVolts)) : Settings.Transfer.FEED_POWER);
                break;
            case OUT:
                motor.setPower(Settings.Transfer.OUT_POWER);
                break;
        }
    }

    /** It's running, the trigger is closed, and no ball is stopping it. */
    public boolean isSpinningFreely() {
        return state == State.PICKUP && !ballAtTrigger && amps > 0.5 && amps < Settings.Transfer.STUCK_AMPS;
    }

    /** A ball is up at the closed trigger, so it's off and braking. */
    public boolean hasBallAtTrigger() {
        return ballAtTrigger;
    }

    public State getState() {
        return state;
    }

    public double getPower() {
        return motor.getPower();
    }

    public double getAmps() {
        return motor.getAmps();
    }

    public double getSpeed() {
        return speed;
    }
}
