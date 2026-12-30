package org.firstinspires.ftc.teamcode.simple;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * The plain backup autonomous. It only uses time, no sensors.
 *
 * Start touching the wall, straight out from our raised hive opening, facing it, turret facing
 * front, 4 balls loaded. It spins up, opens the trigger, shoots, closes the trigger, and drives
 * forward a little to get off the wall. It works the same for red and blue.
 *
 * Tune SHOOTER_POWER until the balls go in from the wall. Everything else is just seconds.
 */
@Autonomous(name = "Simple Auto", group = "1 Backup", preselectTeleOp = "Simple TeleOp")
public class SimpleAuto extends OpMode {

    private static final double SHOOTER_RPM = 2540;         // the same as in Simple TeleOp. GUESS for this spot
    private static final double INTAKE_POWER = 1.0;
    private static final double TRANSFER_POWER = 1.0;
    private static final double LEAVE_POWER = 0.35;
    private static final double TICKS_PER_REV = 28.0;       // for the shooter motors

    // The servo called "Trigger" is a gate between the transfer and the shooter. No ball gets through while it's closed.
    private static final double TRIGGER_CLOSED = 0.908;
    private static final double TRIGGER_OPEN = 0.558;

    // When each thing happens, in seconds after the start.
    private static final double OPEN_TRIGGER = 2.5;     // the shooter needs time to spin up
    private static final double START_FEEDING = 3.0;    // the trigger needs half a second to open
    private static final double START_INTAKE = 3.5;     // the intake helps once the first ball is out
    private static final double STOP_SHOOTING = 7.5;
    private static final double STOP_DRIVING = 8.4;

    private DcMotorEx lfm, lbm, rfm, rbm;
    private DcMotorEx intake, transfer, leftShooter, rightShooter;
    private Servo trigger;
    private String missing = "";        // the names we couldn't find
    private final ElapsedTime timer = new ElapsedTime();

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
        // The shooter should coast. The motors for the wheels and balls should stop right away (findMotor does that).
        if (leftShooter != null) leftShooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        if (rightShooter != null) rightShooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        // Hold the balls back until the shooter is up to speed.
        setTrigger(TRIGGER_CLOSED);

        telemetry.addLine("Ready. Touching the wall, turret facing front, 4 balls loaded?");
        showMissing();
    }

    @Override
    public void start() {
        timer.reset();
    }

    @Override
    public void loop() {
        double time = timer.seconds();

        if (time < STOP_SHOOTING) {
            // Each one turns on when its time comes, and stays on.
            setShooter(shooterPower());
            if (time > OPEN_TRIGGER) setTrigger(TRIGGER_OPEN);
            if (time > START_FEEDING) setPower(transfer, TRANSFER_POWER);
            if (time > START_INTAKE) setPower(intake, INTAKE_POWER);
        } else {
            setShooter(0);
            setPower(transfer, 0);
            setPower(intake, 0);
            setTrigger(TRIGGER_CLOSED);
            if (time < STOP_DRIVING) setDrive(LEAVE_POWER);
            else setDrive(0);
        }

        showMissing();
        telemetry.addData("Time", "%.1f", time);
        telemetry.update();
    }

    @Override
    public void stop() {
        setShooter(0);
        setPower(transfer, 0);
        setPower(intake, 0);
        setDrive(0);
    }

    private void setShooter(double power) {
        // Both motors turn the same wheel.
        setPower(leftShooter, power);
        setPower(rightShooter, power);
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

    /** The motors might count backward, but the wheel only turns one way. So we drop the minus sign. */
    private double getRpm(DcMotorEx motor) {
        return Math.abs(motor.getVelocity()) / TICKS_PER_REV * 60.0;
    }

    private void setDrive(double power) {
        setPower(lfm, power);
        setPower(lbm, power);
        setPower(rfm, power);
        setPower(rbm, power);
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
