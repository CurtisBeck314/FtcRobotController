package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Shoots all four balls in one burst, over and over, at different wheel speeds. Nobody has to press anything after PLAY.
 *
 * "Feed Study" showed on Dec 29 that this is the best way to shoot: open the trigger, then run the intake and the transfer at full
 * power until all four are out. This program answers two questions:
 *   1. Does that work every time? (the first three rounds, all at the same speed)
 *   2. How fast do the balls come out, and how much slower does the wheel get for ball 2, 3 and 4? Film it, and say or write down
 *      nothing: the robot says the speed out loud before every burst.
 *
 * All the steps are the same as in FeedStudy.java: pick up four, count down, shoot OVER THE INTAKE, push out what's left, wait five
 * seconds. If a ball stays behind, it backs up and pushes again. Circle (B) stops everything, and Cross (A) carries on.
 *
 * It remembers which round is next. So after a battery change, just start it again.
 * To change the speeds, change the numbers in ROUNDS. The room at school is only high enough for 3000.
 */
@TeleOp(name = "Burst Study", group = "2 Tests")
public class BurstStudy extends FeedStudy {
    private static final int[][] ROUNDS = {
            {FAST, 3000}, {FAST, 3000}, {FAST, 3000},
            {FAST, 2500}, {FAST, 2000}, {FAST, 2750}, {FAST, 2250},
            {FAST, 2000}, {FAST, 2500}, {FAST, 2250}, {FAST, 2750}, {FAST, 3000}};

    public BurstStudy() {
        super("Burst Study", ROUNDS, "burst-study.txt");
    }
}
