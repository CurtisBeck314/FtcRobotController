package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Control over every single ball. Nothing starts by itself:
 *   R1            pick up four. It stops by itself at four, or press R1 again
 *   Cross (A)     start the wheel (after a warning and three seconds). When the screen says READY, every tap is exactly ONE ball
 *   Triangle (Y)  all that are left
 *   Circle (B)    stop everything
 *   L1 (hold)     push the balls out the front. Only while the wheel is off
 *
 * How it works, and what it learns from every ball: see OneBall.java. "One Ball Tuner" does the same without buttons.
 */
@TeleOp(name = "One Ball", group = "2 Tests")
public class OneBallButtons extends OneBall {
    public OneBallButtons() {
        super("One Ball", false);
    }
}
