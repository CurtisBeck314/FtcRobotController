package org.firstinspires.ftc.teamcode.simple;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * The plain backup program. If anything goes wrong with the fancy one, run this.
 *
 * It has the same buttons as TELE/biobuzz_simple.java, set up the same way: one method for each part of the robot, and
 * loop() calls them all. It doesn't use any other file, so nothing else can break it.
 * Two things are different, because we measured them on December 29: the shooter holds its speed on any battery, and the
 * transfer stops when a ball is at the closed trigger.
 *
 *   GAMEPAD 1
 *   Right stick              drive
 *   Left stick               turn
 *   Right bumper (hold)      intake and transfer in
 *   Left bumper (hold)       intake and transfer out
 *
 *   GAMEPAD 2
 *   Right trigger (hold)     spin the shooter
 *   Triangle (hold)          open the trigger (it's the Y button on some gamepads)
 *
 * To shoot: spin the shooter until the RPM stops climbing, open the trigger, then hold the right bumper.
 *
 * This program never moves the turret. Turn it to face the front by hand before you start.
 */
@TeleOp(name = "Simple TeleOp", group = "1 Backup")
public class SimpleTeleOp extends OpMode {

    // Full power, because a motor that's stuck at part power can make the Expansion Hub stop answering.
    private static final double INTAKE_POWER = 1.0;
    private static final double TRANSFER_POWER = 1.0;
    // Our math says this is right for straight in front of the hive, touching the wall. Faster goes farther. A GUESS until we've tried it there.
    private static final double SHOOTER_RPM = 2540;
    // The transfer pulls this many amps when a ball is stuck at the closed trigger. It's 2 or 3 when it turns.
    private static final double STUCK_AMPS = 4.5;

    // The servo called "Trigger" is a gate between the transfer and the shooter. No ball gets through while it's closed.
    private static final double TRIGGER_CLOSED = 0.908;
    private static final double TRIGGER_OPEN = 0.558;

    private static final double TICKS_PER_REV = 28.0;       // for the shooter motors

    private DcMotorEx lfm, lbm, rfm, rbm;
    private DcMotorEx intake, transfer, leftShooter, rightShooter;
    private Servo trigger;

    private boolean ballAtTrigger;
    private final ElapsedTime transferOn = new ElapsedTime();

    private String missing = "";        // the names we couldn't find

    @Override
    public void init() {
        // The name in quotes has to match the name in the configuration on the Driver Station.
        lfm = findMotor("lfm");
        lbm = findMotor("lbm");
        rfm = findMotor("rfm");
        rbm = findMotor("rbm");
        intake = findMotor("Intake");
        transfer = findMotor("Transfer");
        leftShooter = findMotor("LeftShooter");
        rightShooter = findMotor("RightShooter");
        trigger = findServo("Trigger");

        // Motors on the left are mounted the other way around, so they need to be reversed. The rest are forward.
        reverse(lfm);
        reverse(lbm);

        // Let the shooter coast to a stop instead of braking hard.
        if (leftShooter != null) leftShooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        if (rightShooter != null) rightShooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        // Simple Auto leaves the trigger closed, so this won't move it between Autonomous and TeleOp (rule G403).
        setTrigger(TRIGGER_CLOSED);

        telemetry.addLine("Ready. Turret facing front?");
        showMissing();
    }

    @Override
    public void loop() {
        driveTask();
        intakeTask();
        shooterTask();
        triggerTask();
        telemetryTask();
    }

    private void driveTask() {
        double drive = -gamepad1.right_stick_y;     // up on the stick is negative, so flip it
        double strafe = gamepad1.right_stick_x;
        double turn = gamepad1.left_stick_x;

        double lfPower = drive + strafe + turn;
        double lbPower = drive - strafe + turn;
        double rfPower = drive - strafe - turn;
        double rbPower = drive + strafe - turn;

        // If any wheel wants more than full power, shrink all four the same amount.
        double max = Math.max(Math.abs(lfPower), Math.abs(lbPower));
        max = Math.max(max, Math.abs(rfPower));
        max = Math.max(max, Math.abs(rbPower));
        if (max > 1.0) {
            lfPower /= max;
            lbPower /= max;
            rfPower /= max;
            rbPower /= max;
        }

        setPower(lfm, lfPower);
        setPower(lbm, lbPower);
        setPower(rfm, rfPower);
        setPower(rbm, rbPower);
    }

    private void intakeTask() {
        if (gamepad1.right_bumper) {
            setPower(intake, INTAKE_POWER);
            transferIn();
        } else if (gamepad1.left_bumper) {
            setPower(intake, -INTAKE_POWER);
            setPower(transfer, -TRANSFER_POWER);
            ballAtTrigger = false;
            transferOn.reset();
        } else {
            setPower(intake, 0);
            setPower(transfer, 0);
            transferOn.reset();
        }
    }

    /** Moves balls up. When the first one is at the closed trigger it stops, or the ball gets squeezed past the trigger into the wheel. */
    private void transferIn() {
        if (gamepad2.triangle) {
            ballAtTrigger = false;
        } else if (transfer != null && transferOn.seconds() > 0.15 && transfer.getCurrent(CurrentUnit.AMPS) > STUCK_AMPS) {
            ballAtTrigger = true;       // (every motor pulls a lot in its first 0.15 seconds)
        }
        if (ballAtTrigger) transferOn.reset();
        setPower(transfer, ballAtTrigger ? 0 : TRANSFER_POWER);
    }

    private void shooterTask() {
        // Both motors turn the same wheel.
        if (gamepad2.right_trigger_pressed) {
            double power = shooterPower();
            setPower(leftShooter, power);
            setPower(rightShooter, power);
        } else {
            setPower(leftShooter, 0);
            setPower(rightShooter, 0);
        }
    }

    /**
     * The power that keeps the wheel at SHOOTER_RPM. With the same power all the time, a tired battery shoots short, and so do balls 3 and 4.
     * The numbers are from 2 Shooter Tuner.
     */
    private double shooterPower() {
        double volts = 1.035 + 0.002467 * SHOOTER_RPM;
        if (leftShooter != null) {
            double tooSlow = SHOOTER_RPM - getRpm(leftShooter);
            volts += Math.max(-2, Math.min(2, 0.008 * tooSlow));       // a bit more after a ball, a bit less when it's too fast
        }
        double battery = hardwareMap.voltageSensor.iterator().next().getVoltage();
        return Math.max(0, Math.min(1, volts / Math.max(9, battery)));
    }

    private void triggerTask() {
        if (gamepad2.triangle) {
            setTrigger(TRIGGER_OPEN);
        } else {
            setTrigger(TRIGGER_CLOSED);
        }
    }

    /** Everything on the screen goes here, so it only gets updated once per loop. */
    private void telemetryTask() {
        showMissing();
        if (leftShooter != null) telemetry.addData("Left shooter RPM", "%.0f", getRpm(leftShooter));
        if (rightShooter != null) telemetry.addData("Right shooter RPM", "%.0f", getRpm(rightShooter));
        if (trigger != null) telemetry.addData("Trigger", gamepad2.triangle ? "open" : "closed");
        telemetry.update();
    }

    /** The motors might count backward, but the wheel only turns one way. So we drop the minus sign. */
    private double getRpm(DcMotorEx motor) {
        return Math.abs(motor.getVelocity()) / TICKS_PER_REV * 60.0;
    }

    @Override
    public void stop() {
        setPower(lfm, 0);
        setPower(lbm, 0);
        setPower(rfm, 0);
        setPower(rbm, 0);
        setPower(intake, 0);
        setPower(transfer, 0);
        setPower(leftShooter, 0);
        setPower(rightShooter, 0);
    }

    // ---- Little helpers so a missing motor or servo doesn't stop the whole program ----

    private DcMotorEx findMotor(String name) {
        DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, name);
        if (motor == null) {
            missing += "  " + name;
        } else {
            motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        }
        return motor;
    }

    private Servo findServo(String name) {
        Servo servo = hardwareMap.tryGet(Servo.class, name);
        if (servo == null) missing += "  " + name;
        return servo;
    }

    private void showMissing() {
        if (!missing.isEmpty()) telemetry.addLine("MISSING from the configuration:" + missing);
    }

    private void reverse(DcMotorEx motor) {
        if (motor != null) motor.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    private void setPower(DcMotorEx motor, double power) {
        if (motor != null) motor.setPower(power);
    }

    private void setTrigger(double position) {
        if (trigger != null) trigger.setPosition(position);
    }
}
