package org.firstinspires.ftc.teamcode.simple;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * The plain backup autonomous. It only uses time, no sensors.
 *
 * Start touching the wall, straight out from our raised hive opening, facing it, turret facing
 * front, 4 balls loaded. It spins up, shoots, and drives forward a little to get off the wall.
 * It works the same for red and blue.
 *
 * Tune SHOOTER_POWER until the balls go in from the wall. Everything else is just seconds.
 */
@Autonomous(name = "Simple Auto", group = "1 Backup", preselectTeleOp = "Simple TeleOp")
public class SimpleAuto extends OpMode {

    private static final double SHOOTER_POWER = 0.55;
    private static final double LEAVE_POWER = 0.35;

    // When each thing happens, in seconds after the start.
    private static final double START_FEEDING = 2.5;    // the shooter needs time to spin up
    private static final double START_INTAKE = 3.0;     // the intake helps once the first ball is out
    private static final double STOP_SHOOTING = 7.0;
    private static final double STOP_DRIVING = 7.9;

    private DcMotorEx lfm, lbm, rfm, rbm, intake, transfer, sr, sl;
    private final ElapsedTime timer = new ElapsedTime();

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

        // Motors on the left are mounted the other way around, so they need to be reversed.
        reverse(lfm);
        reverse(lbm);
        reverse(sl);
        // The shooter should coast. The motors for the wheels and balls should stop right away (findMotor does that).
        if (sr != null) sr.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        if (sl != null) sl.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        telemetry.addLine("Ready. Touching the wall, turret facing front, 4 balls loaded?");
    }

    @Override
    public void start() {
        timer.reset();
    }

    @Override
    public void loop() {
        double time = timer.seconds();

        if (time < START_FEEDING) {
            setShooter(SHOOTER_POWER);
        } else if (time < START_INTAKE) {
            setPower(transfer, 1.0);
        } else if (time < STOP_SHOOTING) {
            setPower(intake, 1.0);
        } else if (time < STOP_DRIVING) {
            setShooter(0);
            setPower(transfer, 0);
            setPower(intake, 0);
            setDrive(LEAVE_POWER);
        } else {
            setDrive(0);
        }

        telemetry.addData("Time", "%.1f", time);
        telemetry.update();
    }

    private void setShooter(double power) {
        setPower(sr, power);
        setPower(sl, power);
    }

    private void setDrive(double power) {
        setPower(lfm, power);
        setPower(lbm, power);
        setPower(rfm, power);
        setPower(rbm, power);
    }

    // ---- Little helpers so a missing motor doesn't stop the whole program ----

    private DcMotorEx findMotor(String name) {
        DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, name);
        if (motor == null) telemetry.addLine("Can't find a motor called " + name);
        else motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        return motor;
    }

    private void reverse(DcMotorEx motor) {
        if (motor != null) motor.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    private void setPower(DcMotorEx motor, double power) {
        if (motor != null) motor.setPower(power);
    }
}
