package org.firstinspires.ftc.teamcode.simple;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * The plain backup program. If anything goes wrong with the fancy one, run this.
 *
 * It's set up like DECODE_1 from last season: one method for each part of the robot, and loop()
 * calls them all. It doesn't use any other file, so nothing else can break it.
 *
 *   Left stick       drive             Right stick   turn
 *   Right bumper     intake in         Left bumper   push balls out
 *   Right trigger    spin the shooter  A             feed balls into the shooter
 *   D-pad            shooter power: down is weakest, then left, right, and up is strongest
 *   X / B            turn the turret left / right
 *   BACK             the turret is facing the front right now
 */
@TeleOp(name = "Simple TeleOp", group = "1 Backup")
public class SimpleTeleOp extends OpMode {

    private DcMotorEx lfm, lbm, rfm, rbm;
    private DcMotorEx intake, transfer, sr, sl, turret;

    private double shooterPower = 0.5;
    private static final double TICKS_PER_REV = 28.0;

    // The turret stops itself here so it can't rip its wires. Ticks away from the front.
    // They start out tiny on purpose. "7 Turret Check" prints the real ones to type in here.
    private static final double TURRET_LEFT_LIMIT = 60;     // ticks
    private static final double TURRET_RIGHT_LIMIT = -60;   // ticks
    // "7 Turret Check" says this too. Change it to true if X turns the turret right.
    private static final boolean TURRET_REVERSED = false;

    // What the encoder says when the turret faces the front. "static" means it's still remembered the next
    // time this program runs. Turning the robot on with the turret facing front makes this 0.
    private static int turretFront = 0;

    // If we push the turret and the count doesn't change, the encoder's wire came out. Then the limits above can't
    // work, so the turret stays off until the program starts again.
    private int lastTurretTicks;
    private double turretPower;
    private boolean turretBroken;
    private final ElapsedTime sinceTurretMoved = new ElapsedTime();

    @Override
    public void init() {
        // The name in quotes has to match the name in the configuration on the Driver Station.
        lfm = findMotor("lfm");
        lbm = findMotor("lbm");
        rfm = findMotor("rfm");
        rbm = findMotor("rbm");
        intake = findMotor("intake");
        transfer = findMotor("transfer");
        sr = findMotor("sr");
        sl = findMotor("sl");
        turret = findMotor("turret");

        // Motors on the left are mounted the other way around, so they need to be reversed.
        reverse(lfm);
        reverse(lbm);
        reverse(sl);
        if (TURRET_REVERSED) reverse(turret);

        // Let the shooter coast to a stop instead of braking hard.
        if (sr != null) sr.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        if (sl != null) sl.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        telemetry.addLine("Ready. Turret facing front?");
    }

    @Override
    public void loop() {
        driveTask();
        intakeTask();
        shooterTask();
        turretTask();
        telemetryTask();
    }

    private void driveTask() {
        double drive = -gamepad1.left_stick_y;      // up on the stick is negative, so flip it
        double strafe = gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x;

        double deadzone = 0.05;
        if (Math.abs(drive) < deadzone) drive = 0;
        if (Math.abs(strafe) < deadzone) strafe = 0;
        if (Math.abs(turn) < deadzone) turn = 0;

        double lfPower = drive + strafe + turn;
        double lbPower = drive - strafe + turn;
        double rfPower = drive - strafe - turn;
        double rbPower = drive + strafe - turn;

        // If any wheel wants more than full power, shrink all four the same amount.
        double max = Math.max(Math.abs(lfPower), Math.max(Math.abs(lbPower),
                Math.max(Math.abs(rfPower), Math.abs(rbPower))));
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
            setPower(intake, 1.0);
        } else if (gamepad1.left_bumper) {
            setPower(intake, -0.7);
        } else {
            setPower(intake, 0);
        }
    }

    private void shooterTask() {
        if (gamepad1.dpad_down) shooterPower = 0.4;
        else if (gamepad1.dpad_left) shooterPower = 0.5;
        else if (gamepad1.dpad_right) shooterPower = 0.6;
        else if (gamepad1.dpad_up) shooterPower = 0.75;

        if (gamepad1.right_trigger > 0.1) {
            setPower(sr, shooterPower);
            setPower(sl, shooterPower);
        } else {
            setPower(sr, 0);
            setPower(sl, 0);
        }

        // A pushes balls up into the shooter. Wait until the RPM stops climbing before pressing it.
        if (gamepad1.a) {
            setPower(transfer, 1.0);
        } else if (gamepad1.left_bumper) {
            setPower(transfer, -0.5);
        } else {
            setPower(transfer, 0);
        }
    }

    private void turretTask() {
        if (turret == null) return;
        int ticks = turret.getCurrentPosition();
        if (ticks != lastTurretTicks || turretPower == 0) sinceTurretMoved.reset();
        lastTurretTicks = ticks;
        if (sinceTurretMoved.seconds() > 0.25) turretBroken = true;

        if (gamepad1.back) turretFront = ticks;
        int where = ticks - turretFront;
        if (gamepad1.x && where < TURRET_LEFT_LIMIT && !turretBroken) {
            turretPower = 0.3;
        } else if (gamepad1.b && where > TURRET_RIGHT_LIMIT && !turretBroken) {
            turretPower = -0.3;
        } else {
            turretPower = 0;
        }
        turret.setPower(turretPower);
    }

    private void telemetryTask() {
        telemetry.addData("Shooter power", shooterPower);
        if (sr != null) telemetry.addData("Shooter RPM", "%.0f", sr.getVelocity() / TICKS_PER_REV * 60.0);
        if (turret != null) telemetry.addData("Turret ticks from front", turret.getCurrentPosition() - turretFront);
        if (turretBroken) telemetry.addLine("The turret isn't moving, or its encoder wire came out. It's off.");
        telemetry.update();
    }

    // ---- Little helpers so a missing motor doesn't stop the whole program ----

    private DcMotorEx findMotor(String name) {
        DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, name);
        if (motor == null) {
            telemetry.addLine("Can't find a motor called " + name);
        } else {
            motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        }
        return motor;
    }

    private void reverse(DcMotorEx motor) {
        if (motor != null) motor.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    private void setPower(DcMotorEx motor, double power) {
        if (motor != null) motor.setPower(power);
    }
}
