package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.MatchMemory;
import org.firstinspires.ftc.teamcode.robot.Measured;
import org.firstinspires.ftc.teamcode.robot.Robot;

/**
 * Teaches the robot about its turret. The turret won't move in the main programs until this is done.
 * (Simple TeleOp can move it, but only a little, until you type in the limits this prints at the end.)
 *
 * The first four steps are by hand, with the motor off:
 *   1. Turn the turret to face the robot's FRONT. Press A.
 *   2. Stand BEHIND the robot, looking the same way it does. Turn the turret exactly a quarter turn to YOUR
 *      left. Press A. (If it can't go that far, turn it half of that, 45 degrees, and press X instead.)
 *   3. Keep going left as far as it can safely go (watch the wires). Press A.
 *   4. Turn it back and go RIGHT as far as it can safely go. Press A.
 *   5. Put it back near the front. FINGERS OUT. Press A, and it tests the motor.
 *
 * In step 5 it moves slowly at first, stays well inside the limits, and works out how much power it
 * takes. Then it swings left and right a few times and makes itself calmer if it swings too far.
 *
 *   B stops everything, any time.
 */
@TeleOp(name = "7 Turret Check", group = "2 Tests")
public class TurretCheck extends OpMode {
    enum Step { FRONT, QUARTER_LEFT, FAR_LEFT, FAR_RIGHT, BACK_TO_FRONT, FIND_PUSH_LEFT, FIND_SPEED_LEFT,
        FIND_PUSH_RIGHT, FIND_SPEED_RIGHT, SWING, DONE, STOPPED }

    /** Stay this far from where the hand said the end was. */
    private static final double MARGIN_DEGREES = 5;

    private DcMotorEx motor;
    private Step step = Step.FRONT;
    private final ElapsedTime inStep = new ElapsedTime();
    private String result = "";

    private double front;               // encoder ticks at the front
    private double ticksPerDegree;
    private double min;
    private double max;

    private double push;                // the power we're trying
    private double pushLeft;
    private double pushRight;
    private double degreesPerSecondLeft;
    private double degreesPerSecondRight;
    private double kS, kV, kP, kD;

    private int swing;                  // which swing we're on
    private int calmer;                 // how many times we made it gentler
    private double farthestPast;
    private double secondsToSettle;
    private double from;

    @Override
    public void init() {
        Measured.load();
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        String name = Settings.Names.TURRET_MOTOR;
        motor = name.isEmpty() ? null : hardwareMap.tryGet(DcMotorEx.class, name);
        if (motor == null) return;
        motor.setDirection(Settings.Names.TURRET_MOTOR_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void init_loop() {
        telemetry.addLine(motor == null ? "No motor called \"" + Settings.Names.TURRET_MOTOR + "\". Fix TURRET_MOTOR in Settings."
                : "Press PLAY. The motor stays off until step 5.");
    }

    @Override
    public void start() {
        Robot.forgetPresses(gamepad1);
    }

    @Override
    public void loop() {
        if (motor == null) return;
        if (gamepad1.bWasPressed()) fail("Stopped.");
        boolean a = gamepad1.aWasPressed() && !gamepad1.start;     // START + A is for connecting a gamepad
        boolean x = gamepad1.xWasPressed() && !gamepad1.start;
        double ticks = motor.getCurrentPosition() - front;
        double degrees = ticksPerDegree == 0 ? 0 : ticks / ticksPerDegree;
        double rate = ticksPerDegree == 0 ? 0 : motor.getVelocity() / ticksPerDegree;

        // The most important line in this program. Whatever step we're in, don't go past the ends.
        boolean motorOn = step.ordinal() >= Step.FIND_PUSH_LEFT.ordinal() && step.ordinal() <= Step.SWING.ordinal();
        if (motorOn && (degrees > max + 3 || degrees < min - 3)) fail("It went too far, so I stopped it.");

        switch (step) {
            case FRONT:
                if (a) {
                    front = motor.getCurrentPosition();
                    goTo(Step.QUARTER_LEFT);
                }
                break;
            case QUARTER_LEFT:
                if (a) quarterTurnDone(ticks, 90);
                else if (x) quarterTurnDone(ticks, 45);
                break;
            case FAR_LEFT:
                if (a) {
                    max = degrees - MARGIN_DEGREES;
                    goTo(Step.FAR_RIGHT);
                }
                break;
            case FAR_RIGHT:
                if (a) {
                    min = degrees + MARGIN_DEGREES;
                    if (max - min > 360) fail("Step 2 wasn't a whole quarter turn. Start over.");
                    else if (max < 20 || min > -20) fail("It needs to turn at least 25 degrees each way. Start over.");
                    else goTo(Step.BACK_TO_FRONT);
                }
                break;
            case BACK_TO_FRONT:
                if (a && Math.abs(degrees) < 15) {
                    motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                    push = 0;
                    goTo(Step.FIND_PUSH_LEFT);
                }
                break;

            case FIND_PUSH_LEFT:
                if (findPush(+1, degrees)) {
                    pushLeft = push;
                    goTo(Step.FIND_SPEED_LEFT);
                }
                break;
            case FIND_SPEED_LEFT:
                if (findSpeed(+1, degrees, rate)) {
                    push = 0;
                    goTo(Step.FIND_PUSH_RIGHT);
                }
                break;
            case FIND_PUSH_RIGHT:
                if (findPush(-1, degrees)) {
                    pushRight = push;
                    goTo(Step.FIND_SPEED_RIGHT);
                }
                break;
            case FIND_SPEED_RIGHT:
                if (findSpeed(-1, degrees, rate)) workItOut();
                break;

            case SWING:
                swing(degrees, rate);
                break;

            default:
                motor.setPower(0);
        }
        show(degrees);
    }

    private void quarterTurnDone(double ticks, double turned) {
        if (Math.abs(ticks) < 20) {
            result = "The encoder barely moved. Is its wire plugged in?";
            return;
        }
        if (ticks < 0) {
            // Left has to count up. Turning the motor's direction around fixes the counting and the power together.
            // Nothing gets saved until the very end, so stopping halfway leaves the old numbers alone.
            motor.setDirection(isReversed() ? DcMotorSimple.Direction.FORWARD : DcMotorSimple.Direction.REVERSE);
            front = -front;
            ticks = -ticks;
            result = "It counted backward, so I'm turning TURRET_MOTOR_REVERSED around.";
        }
        ticksPerDegree = ticks / turned;
        goTo(Step.FAR_LEFT);
    }

    private boolean isReversed() {
        return motor.getDirection() == DcMotorSimple.Direction.REVERSE;
    }

    /** Push a tiny bit harder until it moves. Returns true when it did. */
    private boolean findPush(int direction, double degrees) {
        if (inStep.seconds() < 0.3) {           // sit still for a moment first
            from = degrees;
            motor.setPower(0);
            return false;
        }
        push = 0.10 * (inStep.seconds() - 0.3); // 0.10 more power every second
        motor.setPower(direction * push);
        double moved = (degrees - from) * direction;
        if (moved < -3) {
            fail("It turns the wrong way. Swap the turret motor's two power wires and do this again.");
            return false;
        }
        if (push > 0.5) {
            fail("It never moved, even at half power. Is it stuck, or unplugged?");
            return false;
        }
        return moved > 1;
    }

    /** Run at a little more power and see how fast it goes. Returns true when it knows. */
    private boolean findSpeed(int direction, double degrees, double rate) {
        double power = push + 0.12;
        motor.setPower(direction * power);
        double room = direction > 0 ? max - degrees : degrees - min;
        // Stop early enough to slow down before the end.
        boolean outOfRoom = room < 10 + Math.abs(rate) * 0.15;
        if (inStep.seconds() < 0.6 && !outOfRoom) return false;
        if (direction > 0) degreesPerSecondLeft = rate;
        else degreesPerSecondRight = -rate;
        motor.setPower(0);
        return true;
    }

    private void workItOut() {
        double speed = (degreesPerSecondLeft + degreesPerSecondRight) / 2;
        if (speed < 5) {
            fail("It barely moved. Something is rubbing, or the gears are slipping.");
            return;
        }
        // It keeps moving with a bit less push than it took to get going.
        kS = 0.8 * (pushLeft + pushRight) / 2;
        kV = ((pushLeft + pushRight) / 2 + 0.12 - kS) / speed;
        kP = 10 * kV;
        kD = 0.4 * kV;
        swing = 0;
        calmer = 0;
        startSwing();
        goTo(Step.SWING);
    }

    private double swingTarget(int which) {
        double size = Math.min(45, 0.7 * Math.min(max, -min));
        return which == 0 ? size : (which == 1 ? -size : 0);
    }

    private void startSwing() {
        farthestPast = 0;
        secondsToSettle = 0;
        from = Double.NaN;
        inStep.reset();
    }

    /** Swing to a few angles like a real aim would, and watch how far it goes past. */
    private void swing(double degrees, double rate) {
        double target = swingTarget(swing);
        if (Double.isNaN(from)) from = degrees;
        double off = target - degrees;
        double power = kP * off - kD * rate + kS * Math.max(-1, Math.min(1, off / 0.7));
        power = Math.max(-Settings.Turret.MAX_POWER, Math.min(Settings.Turret.MAX_POWER, power));
        motor.setPower(power);

        double past = (degrees - target) * Math.signum(target - from);
        farthestPast = Math.max(farthestPast, past);
        if (Math.abs(off) > Settings.Turret.READY_DEGREES) secondsToSettle = inStep.seconds();
        if (inStep.seconds() < 1.5) return;

        if ((farthestPast > 3 || secondsToSettle > 1.2) && calmer < 6) {
            // Too jumpy. Pull a little less hard and resist speed a little more, then try this swing again.
            kP *= 0.75;
            kD *= 1.15;
            calmer++;
            swing = 0;
            startSwing();
            return;
        }
        result = String.format(java.util.Locale.US, "Last swing: %.0f degrees in %.2f s, went %.1f past.",
                Math.abs(target - from), secondsToSettle, farthestPast);
        swing++;
        if (swing < 3) startSwing();
        else save();
    }

    private void save() {
        motor.setPower(0);
        Measured.put("Names.TURRET_MOTOR_REVERSED", isReversed() ? 1 : 0);
        Measured.put("Turret.TICKS_PER_TURN", ticksPerDegree * 360);
        Measured.put("Turret.MIN_DEGREES", min);
        Measured.put("Turret.MAX_DEGREES", max);
        Measured.put("Turret.KS", kS);
        Measured.put("Turret.KV", kV);
        Measured.put("Turret.KP", kP);
        Measured.put("Turret.KD", kD);
        Measured.put("Turret.CHECKED", 1);
        Measured.save();
        MatchMemory.turretFrontTicks = front;
        MatchMemory.turretLastTicks = motor.getCurrentPosition();
        MatchMemory.turretBroke = false;        // it just passed, so it isn't broken anymore
        result += String.format(java.util.Locale.US, "\nDONE. Saved on the robot. The turret works in every program now.\n"
                + "The first swing should have gone %.0f degrees to the robot's LEFT. If it didn't, do this again.", swingTarget(0));
        goTo(Step.DONE);
    }

    private void fail(String why) {
        motor.setPower(0);
        result = why + " Press STOP and start this program again.";
        goTo(Step.STOPPED);
    }

    private void goTo(Step next) {
        step = next;
        inStep.reset();
    }

    private void show(double degrees) {
        switch (step) {
            case FRONT:
                telemetry.addLine("1. By hand, turn the turret to face the robot's FRONT. Press A.");
                break;
            case QUARTER_LEFT:
                telemetry.addLine("2. Stand BEHIND the robot, looking the way it looks. Turn the turret exactly a quarter turn to YOUR LEFT. Press A.");
                telemetry.addLine("If it can't go that far, turn it exactly HALF of that (45 degrees) and press X instead.");
                break;
            case FAR_LEFT:
                telemetry.addLine("3. Keep going LEFT as far as is safe. Watch the wires. Press A.");
                break;
            case FAR_RIGHT:
                telemetry.addLine("4. Now go RIGHT as far as is safe. Press A.");
                break;
            case BACK_TO_FRONT:
                telemetry.addLine("5. Put it back near the front. FINGERS OUT, it's going to move. Press A.");
                break;
            case DONE:
            case STOPPED:
                break;
            default:
                telemetry.addLine("Testing the motor. B = stop.  (" + step + ")");
        }
        telemetry.addData("Turret", "%.1f degrees", degrees);
        if (!result.isEmpty()) telemetry.addLine(result);
        if (step == Step.DONE) {
            telemetry.addLine(String.format(java.util.Locale.US,
                    "TICKS_PER_TURN = %.0f\nMIN_DEGREES = %.0f\nMAX_DEGREES = %.0f\nKS = %.3f\nKV = %.5f\nKP = %.4f\nKD = %.5f",
                    ticksPerDegree * 360, min, max, kS, kV, kP, kD));
            telemetry.addLine(String.format(java.util.Locale.US,
                    "To use the turret in Simple TeleOp too, type these into that file:\n"
                            + "TURRET_LEFT_LIMIT = %.0f\nTURRET_RIGHT_LIMIT = %.0f\nTURRET_REVERSED = %b",
                    max * ticksPerDegree, min * ticksPerDegree, isReversed()));
        }
    }

    @Override
    public void stop() {
        if (motor != null) motor.setPower(0);
    }
}
