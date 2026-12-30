package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Learns how to shoot exactly one ball at a time, all by itself. It picks up four, warns, shoots them one by one, and does that
 * again until it got five rounds in a row where every ball went out alone. Then the intake goes forward, back, forward, back.
 *
 * What it learns is saved on the robot, and "One Ball" (the one with buttons) uses it. How it works: see OneBall.java.
 */
@TeleOp(name = "One Ball Tuner", group = "2 Tests")
public class OneBallTuner extends OneBall {
    public OneBallTuner() {
        super("One Ball Tuner", true);
    }
}
