package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;

import java.util.List;

/**
 * The servo gate between the transfer and the shooter wheel. No ball gets to the wheel while it's closed, so the
 * transfer can push balls up against it while we're picking them up.
 *
 * A servo can't tell us where it is. So after we tell it to move, we wait Settings.Trigger.SECONDS and then call it done.
 *
 * This is the servo called "Trigger". It has nothing to do with the triggers on the gamepad.
 */
public final class Trigger {
    private final Servo servo;              // null if the robot doesn't have one
    private boolean open;                   // what we asked for
    private double sent = -1;               // the position we sent last
    private boolean sayItAgain;             // a hub was quiet, so the last position might have gotten lost
    private final ElapsedTime sinceTold = new ElapsedTime();

    /**
     * This closes it, so it can move for a moment when you press INIT. Our other program does exactly the same. It's
     * the only thing on the robot that's allowed to move before START.
     */
    public Trigger(HardwareMap hardwareMap, List<String> problems) {
        String name = Settings.Names.TRIGGER;
        servo = name.isEmpty() ? null : hardwareMap.tryGet(Servo.class, name);
        if (servo == null && !name.isEmpty()) {
            problems.add("No servo called \"" + name + "\" in the configuration. Nothing holds the balls back, so the transfer stays off while picking up.");
        }
        setOpen(false);
    }

    /** Open it or close it. Call it as often as you like, because it only talks to the servo when something changes. */
    public void setOpen(boolean wantOpen) {
        open = wantOpen;
        double position = open ? Settings.Trigger.OPEN : Settings.Trigger.CLOSED;
        if (position == sent && !sayItAgain) return;
        if (position != sent) sinceTold.reset();
        if (sayItAgain && servo != null) {
            // The SDK skips a position it already sent in the last half second, even if it got lost. So send a slightly
            // different one first, like Motor does.
            servo.setPosition(position > 0.5 ? position - 0.002 : position + 0.002);
        }
        sent = position;
        sayItAgain = false;
        if (servo != null) servo.setPosition(position);
    }

    /** True once it had time to open all the way. With no trigger there's nothing to wait for. */
    public boolean isOpen() {
        return open && (servo == null || sinceTold.seconds() > Settings.Trigger.SECONDS);
    }

    /** True once it had time to close all the way. Never true with no trigger, because then nothing holds the balls back. */
    public boolean isClosed() {
        return servo != null && !open && sinceTold.seconds() > Settings.Trigger.SECONDS;
    }

    /** The next setOpen() sends the position again, even if it's the same. In case the servo never got the message. */
    public void sendAgain() {
        sayItAgain = true;
    }

    /**
     * A hub was quiet for this many seconds, and now it's back. If we told the servo something in that time it got lost, so
     * the next setOpen() says it again. (Not from here, because this also gets called during INIT, and then nothing may move.)
     */
    public void hubCameBack(double quietSeconds) {
        sayItAgain = true;
        if (sinceTold.seconds() < quietSeconds) sinceTold.reset();      // it only starts moving now
    }
}
