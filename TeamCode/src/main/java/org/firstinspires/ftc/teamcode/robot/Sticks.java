package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Settings;

/**
 * Reads the two sticks. RIGHT_STICK_DRIVES in Settings says which stick drives and which one turns, and this is the
 * only place that looks at it. So every program does it the same way.
 *
 * They're all -1 to 1. Up and left on a stick are negative, so there's a minus in front to flip them around.
 */
public final class Sticks {
    private Sticks() {
    }

    public static double forward(Gamepad pad) {
        return -(Settings.Drive.RIGHT_STICK_DRIVES ? pad.right_stick_y : pad.left_stick_y);
    }

    public static double left(Gamepad pad) {
        return -(Settings.Drive.RIGHT_STICK_DRIVES ? pad.right_stick_x : pad.left_stick_x);
    }

    /** Turning left is positive. */
    public static double turn(Gamepad pad) {
        return -(Settings.Drive.RIGHT_STICK_DRIVES ? pad.left_stick_x : pad.right_stick_x);
    }

    /** True once for every click of the stick that drives. */
    public static boolean driveStickWasClicked(Gamepad pad) {
        // Ask about both, or an old click on the other stick would still be waiting there.
        boolean leftClicked = pad.leftStickButtonWasPressed();
        boolean rightClicked = pad.rightStickButtonWasPressed();
        return Settings.Drive.RIGHT_STICK_DRIVES ? rightClicked : leftClicked;
    }
}
