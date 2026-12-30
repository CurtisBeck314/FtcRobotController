package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoController;

/**
 * Turns on the 5 volts of a hub's servo sockets, without moving a servo.
 *
 * A hub keeps its servo sockets OFF until a program sends a signal to one of them. Then all six get power. A servo without power
 * can't say where it is either, so its position wire reads 0.00 volts. That's what happened on Dec 29.
 *
 * So this sends a signal to a socket that has NO servo in the configuration. Our own servo gets power, but no order to move, and
 * the position wire works. The power stays on until the program stops.
 */
public final class ServoPower {
    /** An Axon needs a moment to start up. Before that, its position wire can say anything. */
    public static final double START_SECONDS = 0.5;
    private static final int SOCKETS = 6;

    private ServoPower() {
    }

    /** @return false if it couldn't, because every socket of that hub has a servo. Then send your servo a signal to give it power. */
    public static boolean turnOn(HardwareMap hardwareMap, CRServo servo) {
        ServoController hub = servo == null ? null : servo.getController();
        if (hub == null) return false;
        boolean[] taken = new boolean[SOCKETS];
        for (CRServo other : hardwareMap.getAll(CRServo.class)) if (other.getController() == hub) take(taken, other.getPortNumber());
        for (Servo other : hardwareMap.getAll(Servo.class)) if (other.getController() == hub) take(taken, other.getPortNumber());
        for (int socket = 0; socket < SOCKETS; socket++) {
            if (taken[socket]) continue;
            hub.setServoPosition(socket, 0.5);
            return true;
        }
        return false;
    }

    private static void take(boolean[] taken, int socket) {
        if (socket >= 0 && socket < taken.length) taken[socket] = true;
    }
}
