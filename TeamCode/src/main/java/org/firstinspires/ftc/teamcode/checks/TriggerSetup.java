package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.Measured;

import java.util.Locale;

/**
 * Sets the two places the Trigger servo goes to: CLOSED (it holds the balls) and OPEN (out of the way). Only the trigger moves.
 *
 *   Square (X)          go to CLOSED
 *   Triangle (Y)        go to OPEN
 *   D-pad up / down     move it a little (0.01). Up is toward CLOSED, down is toward OPEN. Hold it to keep going
 *   D-pad right / left  move it a tiny bit (0.002). Right is toward CLOSED, left is toward OPEN
 *   Cross (A)           go to the other end, to see if it catches
 *   R1                  back and forth five times
 *   Circle (B)          done. The two numbers stay on the screen, and the trigger stays where it is
 *   Hold SHARE          back to the numbers in Settings.java
 *
 * Every change is saved on the robot right away, and all of our programs use it from then on. The numbers are Trigger.CLOSED and
 * Trigger.OPEN in Settings.java. If somebody types new ones there, those win.
 *
 * Nothing moves during INIT, or before you press the first button. TAKE THE BALLS OUT FIRST, and keep fingers away from it.
 */
@TeleOp(name = "Trigger Setup", group = "2 Tests")
public class TriggerSetup extends OpMode {
    private static final double STEP = 0.01;
    private static final double TINY_STEP = 0.002;

    private Servo servo;
    private double closedInCode;
    private double openInCode;

    private boolean moved;          // nothing happens before the first button
    private boolean atOpen;
    private boolean done;
    private int flips;              // how many more times it still goes back and forth
    private boolean notSaved;
    private final ElapsedTime sinceFlip = new ElapsedTime();
    private final ElapsedTime sinceChange = new ElapsedTime();
    private final ElapsedTime sinceStep = new ElapsedTime();
    private final ElapsedTime held = new ElapsedTime();
    private final ElapsedTime shareHeld = new ElapsedTime();
    private double lastDirection;

    @Override
    public void init() {
        Measured.load();
        closedInCode = Measured.inCode("Trigger.CLOSED");
        openInCode = Measured.inCode("Trigger.OPEN");
        servo = hardwareMap.tryGet(Servo.class, Settings.Names.TRIGGER);
        telemetry.setMsTransmissionInterval(50);
    }

    @Override
    public void init_loop() {
        if (servo == null) telemetry.addLine("There's no servo called \"" + Settings.Names.TRIGGER + "\" in the configuration.");
        telemetry.addLine("ALL BALLS OUT. Only the trigger will move, and only when you press something.");
        telemetry.addLine("Press PLAY.");
        showNumbers();
    }

    @Override
    public void start() {
        org.firstinspires.ftc.teamcode.robot.Robot.forgetPresses(gamepad1);
    }

    @Override
    public void loop() {
        if (gamepad1.xWasPressed()) goTo(false);
        if (gamepad1.yWasPressed()) goTo(true);
        if (gamepad1.aWasPressed() && !gamepad1.start && moved) goTo(!atOpen);
        if (gamepad1.rightBumperWasPressed() && moved) {
            goTo(!atOpen);
            flips = 9;
        }
        if (gamepad1.bWasPressed() && !gamepad1.start) {
            done = true;
            flips = 0;
        }
        if (flips > 0 && sinceFlip.seconds() > 0.7) {
            int more = flips - 1;
            goTo(!atOpen);
            flips = more;
        }
        if (moved && !done && flips == 0) dpad();

        if (!gamepad1.back) shareHeld.reset();
        if (shareHeld.seconds() > 1) {
            shareHeld.reset();
            change(false, closedInCode);
            change(true, openInCode);
        }
        if (servo != null && moved) servo.setPosition(atOpen ? Settings.Trigger.OPEN : Settings.Trigger.CLOSED);
        // Saving takes a moment, so while somebody holds the D-pad it waits until they let go.
        if (notSaved && sinceChange.seconds() > 0.25) save();
        show();
    }

    private void goTo(boolean open) {
        atOpen = open;
        moved = true;
        done = false;
        flips = 0;
        sinceFlip.reset();
    }

    /** One step for every press. After holding it for half a second it keeps going, seven steps every second. */
    private void dpad() {
        double toClosed = Settings.Trigger.CLOSED >= Settings.Trigger.OPEN ? 1 : -1;
        double step = gamepad1.dpad_up ? STEP : gamepad1.dpad_down ? -STEP : gamepad1.dpad_right ? TINY_STEP : gamepad1.dpad_left ? -TINY_STEP : 0;
        boolean pressed = step != 0 && step != lastDirection;
        if (step == 0 || pressed) held.reset();
        lastDirection = step;
        if (step == 0 || (!pressed && (held.seconds() < 0.5 || sinceStep.seconds() < 0.14))) return;
        sinceStep.reset();
        double now = atOpen ? Settings.Trigger.OPEN : Settings.Trigger.CLOSED;
        double next = Math.rint((now + step * toClosed) * 1000) / 1000;
        // The ends can't pass each other.
        double other = atOpen ? Settings.Trigger.CLOSED : Settings.Trigger.OPEN;
        if (Math.abs(next - other) < 0.05) return;
        change(atOpen, Math.max(0, Math.min(1, next)));
    }

    private void change(boolean open, double position) {
        Measured.put(open ? "Trigger.OPEN" : "Trigger.CLOSED", position);
        notSaved = true;
        sinceChange.reset();
    }

    private void save() {
        notSaved = false;
        Measured.save();
        RobotLog.ii("TriggerSetup", String.format(Locale.US, "CLOSED %.3f OPEN %.3f", Settings.Trigger.CLOSED, Settings.Trigger.OPEN));
    }

    private void showNumbers() {
        telemetry.addLine(String.format(Locale.US, "%sCLOSED = %.3f     (was %.3f)", moved && !atOpen ? ">> " : "", Settings.Trigger.CLOSED, closedInCode));
        telemetry.addLine(String.format(Locale.US, "%sOPEN   = %.3f     (was %.3f)", moved && atOpen ? ">> " : "", Settings.Trigger.OPEN, openInCode));
    }

    private void show() {
        if (done) telemetry.addLine("DONE. TAKE A PICTURE OF THIS.");
        else if (!moved) telemetry.addLine("Press Square for CLOSED, or Triangle for OPEN.");
        else telemetry.addLine("It's at " + (atOpen ? "OPEN" : "CLOSED") + ". The D-pad moves this end.");
        telemetry.addLine();
        showNumbers();
        telemetry.addLine(!Measured.getProblem().isEmpty() ? Measured.getProblem() : notSaved ? "saving..." : "Saved on the robot.");
        double now = atOpen ? Settings.Trigger.OPEN : Settings.Trigger.CLOSED;
        if (moved && (now <= 0 || now >= 1)) telemetry.addLine("That's as far as the servo goes on this side.");
        telemetry.addLine();
        telemetry.addLine("Square = go to CLOSED      Triangle = go to OPEN");
        telemetry.addLine("D-pad up / right = more closed      D-pad down / left = more open");
        telemetry.addLine("(up and down 0.01, left and right 0.002)");
        telemetry.addLine("Cross = other end      R1 = back and forth five times      Circle = done");
        telemetry.addLine("Hold SHARE = the old numbers");
        if (servo == null) telemetry.addLine("There's no servo called \"" + Settings.Names.TRIGGER + "\" in the configuration.");
    }

    @Override
    public void stop() {
        if (notSaved) save();
    }
}
