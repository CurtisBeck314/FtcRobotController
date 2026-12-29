package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.Robot;

import java.util.Locale;

/**
 * Finds out if the two turret servos work, which way each one turns, and if they fight each other.
 *
 * Robot up on blocks or sitting still. The turret facing the front, and NOT tied down. Fingers out of the gears.
 *
 *   D-pad left/right   pick Turret1, Turret2 or BOTH
 *   A                  nudge it forward. It stops by itself, even if you keep holding
 *   B                  nudge it backward
 *   Left/right bumper  "that A nudge turned the turret to its LEFT / RIGHT". Look from behind the robot
 *   Hold Y             tell it to stand still
 *   D-pad up/down      move its middle a little, for when it doesn't stand still
 *   X                  longer nudges
 *
 * Only the servo you picked gets a signal. The other one is limp, so they can't fight. BOTH only works after you've said
 * which way each one goes.
 *
 * Do this for Turret1, then for Turret2:
 *   1. Tap A. The turret should move a little and stop. If it JUMPS to one spot and stays there, it isn't set up as a
 *      spinning servo. Press STOP.
 *   2. Press the bumper for the way it went.
 *   3. Hold Y. If the turret creeps, tap D-pad up or down (keep holding Y) until it stands still.
 * Then pick BOTH and tap A. The turret should turn left, at least as well as with one. If it hums or hardly moves, they fight.
 *
 * It doesn't save anything. Take a photo of the screen when you're done.
 */
@TeleOp(name = "Turret Servo Check", group = "2 Tests")
public class TurretServoCheck extends OpMode {
    private static final double POWER = 0.2;
    private static final double[] NUDGES = {0.12, 0.25, 0.5, 1.0};     // seconds
    private static final double MIDDLE_STEP = 0.01;
    private static final double FARTHEST_MIDDLE = 0.15;
    private static final int BOTH = 2;

    private final String[] names = {Settings.Names.TURRET_SPIN_1, Settings.Names.TURRET_SPIN_2};
    private final CRServo[] servos = new CRServo[2];
    private final double[] middle = new double[2];      // the power where it stands still
    private final int[] leftOnA = new int[2];           // 1 if A turns the turret left, -1 if right, 0 if nobody said yet
    private final boolean[] awake = new boolean[2];     // it's getting a signal
    private int picked;
    private int nudge;
    private int going;                                  // 1 forward, -1 backward, 0 not nudging
    private final ElapsedTime sinceNudge = new ElapsedTime();

    @Override
    public void init() {
        // We don't tell the servos anything here, because that could make them move.
        for (int i = 0; i < 2; i++) servos[i] = hardwareMap.tryGet(CRServo.class, names[i]);
        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Turret facing the front and not tied down. Fingers out of the gears. Then press PLAY.");
        for (int i = 0; i < 2; i++) telemetry.addData(names[i], servos[i] == null ? "NOT IN THE CONFIGURATION" : "found");
    }

    @Override
    public void start() {
        Robot.forgetPresses(gamepad1);
    }

    @Override
    public void loop() {
        boolean aPressed = gamepad1.aWasPressed() && !gamepad1.start;      // START + A is for connecting a gamepad
        boolean bPressed = gamepad1.bWasPressed() && !gamepad1.start;
        boolean canGo = picked != BOTH || (leftOnA[0] != 0 && leftOnA[1] != 0);

        if (going != 0 && sinceNudge.seconds() > NUDGES[nudge]) going = 0;
        if (going == 0) {
            if (gamepad1.dpadLeftWasPressed()) picked = Math.max(0, picked - 1);
            if (gamepad1.dpadRightWasPressed()) picked = Math.min(BOTH, picked + 1);
            if (gamepad1.xWasPressed()) nudge = (nudge + 1) % NUDGES.length;
            if (canGo && (aPressed || bPressed)) {
                going = aPressed ? 1 : -1;
                sinceNudge.reset();
            }
        }
        // Let go of the button, and it stops right away.
        if (going == 1 && !gamepad1.a || going == -1 && !gamepad1.b) going = 0;

        if (picked != BOTH) {
            if (gamepad1.leftBumperWasPressed()) leftOnA[picked] = 1;
            if (gamepad1.rightBumperWasPressed()) leftOnA[picked] = -1;
            if (gamepad1.dpadUpWasPressed()) moveMiddle(MIDDLE_STEP);
            if (gamepad1.dpadDownWasPressed()) moveMiddle(-MIDDLE_STEP);
        }

        for (int i = 0; i < 2; i++) {
            boolean mine = picked == i || picked == BOTH && canGo;
            // With BOTH, A always means left, so each one turns its own way.
            int direction = picked == BOTH ? going * leftOnA[i] : going;
            if (mine && going != 0) run(i, middle[i] + direction * POWER);
            else if (mine && gamepad1.y) run(i, middle[i]);
            else goLimp(i);
        }
        show(canGo);
    }

    private void moveMiddle(double change) {
        middle[picked] = Math.max(-FARTHEST_MIDDLE, Math.min(FARTHEST_MIDDLE, middle[picked] + change));
    }

    private void run(int which, double power) {
        if (servos[which] == null) return;
        servos[which].setPower(power);
        awake[which] = true;
    }

    /** No signal at all, so it doesn't push. */
    private void goLimp(int which) {
        if (!awake[which]) return;
        awake[which] = false;
        if (servos[which] instanceof PwmControl) ((PwmControl) servos[which]).setPwmDisable();
        else servos[which].setPower(0);
    }

    private void show(boolean canGo) {
        telemetry.addLine("Picked: " + (picked == BOTH ? "BOTH (A (cross) = left, B (circle) = right)" : names[picked]) + "   (D-pad left/right)");
        telemetry.addLine(!canGo ? "First pick each one, tap A (cross), and press the bumper for the way the turret went."
                : going != 0 ? "NUDGING" : gamepad1.y ? "STANDING STILL. Does it creep? D-pad up/down fixes it."
                : "A and B nudge. Hold Y = stand still. Bumper = the way A went.");
        telemetry.addData("Nudge", "%.2f seconds (X (square) changes it)", NUDGES[nudge]);
        for (int i = 0; i < 2; i++) {
            String way = leftOnA[i] == 0 ? "?" : leftOnA[i] > 0 ? "LEFT" : "RIGHT";
            telemetry.addLine(names[i] + (servos[i] == null ? "   NOT IN THE CONFIGURATION"
                    : String.format(Locale.US, "   A goes %s, middle %+.2f", way, middle[i])));
        }
        if (leftOnA[0] != 0 && leftOnA[1] != 0) {
            telemetry.addLine(leftOnA[0] == leftOnA[1] ? "They go the same way, so they get the same power."
                    : "They go opposite ways, so one of them has to be reversed or they fight.");
        }
        telemetry.addLine("If it JUMPS to one spot and stays there, press STOP. Then it isn't set up as a spinning servo.");
    }

    @Override
    public void stop() {
        for (int i = 0; i < 2; i++) goLimp(i);
    }
}
