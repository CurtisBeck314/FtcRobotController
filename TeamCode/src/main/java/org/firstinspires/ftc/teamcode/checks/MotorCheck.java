package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.Robot;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Run this first. It finds every motor on the robot by itself, so it works no matter what they're
 * called, and it's how we learn the names.
 *
 * ROBOT UP ON BLOCKS.
 *
 *   D-pad up/down     pick a motor
 *   Hold A            run it forward, gently
 *   Hold B            run it backward
 *   D-pad left/right  how much power (starts at 0.2)
 *
 * The turret motor only runs for a moment each time you press, so it can't wind its wires up. If your turret
 * motor isn't the one called TURRET_MOTOR in Settings, just tap the button.
 *
 * The brakes are off in this program (except the turret's), so you can turn any wheel by hand and watch its ticks.
 *
 * For each motor, look at the robot and check:
 *   1. It's the motor you expected. If not, two wires are swapped.
 *   2. "Encoder" says OK. BACKWARD only matters for the turret motor. The other motors in this code don't mind.
 *      If it says NOT MOVING, the encoder wire is unplugged.
 *   3. The amps are about like the others. High amps with a slow speed means something is rubbing.
 *
 * This program skips the REVERSED lines in Settings, so a motor with REVERSED = true turns backward when you hold A.
 * For the left wheels that's right. Don't change anything because of it.
 *
 * If two motors turn the same wheel, they'll both show ticks when either one runs.
 */
@TeleOp(name = "1 Motor Check", group = "2 Tests")
public class MotorCheck extends OpMode {
    private final List<DcMotorEx> motors = new ArrayList<>();
    private final List<String> names = new ArrayList<>();
    private final List<String> results = new ArrayList<>();
    private final List<String> others = new ArrayList<>();
    private int picked;
    private double power = 0.2;
    private double startTicks;
    private boolean wasRunning;
    private double topAmps;
    private double topSpeed;
    private final ElapsedTime running = new ElapsedTime();
    /** How long the turret motor may run each time, in seconds. */
    private static final double TURRET_NUDGE = 0.2;
    private boolean nudged;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        motors.addAll(hardwareMap.getAll(DcMotorEx.class));
        Collections.sort(motors, (one, other) -> (one.getConnectionInfo()).compareTo(other.getConnectionInfo()));
        for (DcMotorEx motor : motors) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            names.add(nameOf(motor) + "   (" + motor.getConnectionInfo().replace("USB (embedded); ", "") + ")");
            results.add("");
            if (isTurret(names.size() - 1)) motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        for (Servo servo : hardwareMap.getAll(Servo.class)) others.add("servo  " + nameOf(servo));
        for (CRServo servo : hardwareMap.getAll(CRServo.class)) others.add("spinning servo  " + nameOf(servo));
        for (com.qualcomm.hardware.gobilda.GoBildaPinpointDriver pinpoint
                : hardwareMap.getAll(com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.class)) others.add("pinpoint  " + nameOf(pinpoint));
        telemetry.setMsTransmissionInterval(100);
    }

    private String nameOf(HardwareDevice device) {
        StringBuilder all = new StringBuilder();
        for (String name : hardwareMap.getNamesOf(device)) all.append(all.length() > 0 ? " / " : "").append(name);
        return all.toString();
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Found " + motors.size() + " motors. ROBOT UP ON BLOCKS, then press PLAY.");
        for (String name : names) telemetry.addLine("  motor  " + name);
        for (String other : others) telemetry.addLine("  " + other);
    }

    @Override
    public void start() {
        Robot.forgetPresses(gamepad1);
    }

    @Override
    public void loop() {
        if (motors.isEmpty()) {
            telemetry.addLine("No motors in this configuration. Check the active configuration on the Driver Station.");
            return;
        }
        boolean forward = gamepad1.a && !gamepad1.start;           // START + A is for connecting a gamepad
        boolean backward = gamepad1.b && !forward;
        boolean run = forward || backward;
        // The turret can rip its wires if it keeps going, so it only gets a nudge.
        if (isTurret(picked) && wasRunning && running.seconds() > TURRET_NUDGE) nudged = true;
        if (!run) nudged = false;
        if (nudged) run = false;

        if (!run) {
            if (gamepad1.dpadUpWasPressed()) picked = (picked + motors.size() - 1) % motors.size();
            if (gamepad1.dpadDownWasPressed()) picked = (picked + 1) % motors.size();
        }
        if (gamepad1.dpadLeftWasPressed()) power = Math.max(0.1, power - 0.1);
        if (gamepad1.dpadRightWasPressed()) power = Math.min(1.0, power + 0.1);

        DcMotorEx motor = motors.get(picked);
        double ticks = motor.getCurrentPosition();
        if (run && !wasRunning) {
            startTicks = ticks;
            topAmps = 0;
            topSpeed = 0;
            running.reset();
        }
        wasRunning = run;
        for (DcMotorEx other : motors) {
            if (other != motor) stopIfMoving(other);
        }
        if (run) motor.setPower(forward ? power : -power);
        else stopIfMoving(motor);

        double speed = motor.getVelocity();
        double amps = motor.getCurrent(CurrentUnit.AMPS);
        if (run && running.seconds() > (isTurret(picked) ? 0.1 : 0.4)) {
            // Skip the first moment, because every motor pulls hard while it starts.
            topAmps = Math.max(topAmps, amps);
            topSpeed = Math.max(topSpeed, Math.abs(speed));
            double moved = (ticks - startTicks) * (forward ? 1 : -1);
            String encoder = Math.abs(moved) < 5 ? "NOT MOVING" : (moved > 0 ? "OK"
                    : isTurret(picked) ? "BACKWARD (swap its two power wires)" : "BACKWARD (that's fine)");
            results.set(picked, String.format(java.util.Locale.US, "encoder %s, %.0f ticks/s, %.1f A at %.1f power",
                    encoder, topSpeed, topAmps, power));
        }

        telemetry.addLine("D-pad picks. Hold A forward, B backward.");
        telemetry.addLine("Motors with REVERSED = true in Settings (like the left wheels) go backward on A here. That's right.");
        for (int i = 0; i < motors.size(); i++) {
            telemetry.addLine((i == picked ? "> " : "   ") + names.get(i));
            if (!results.get(i).isEmpty()) telemetry.addLine("        " + results.get(i));
        }
        telemetry.addData("Power", "%.1f", power);
        telemetry.addData("Now", "%.0f ticks, %.0f ticks/s, %.2f A", ticks, speed, amps);
    }

    private boolean isTurret(int which) {
        return !Settings.Names.TURRET_MOTOR.isEmpty() && names.get(which).startsWith(Settings.Names.TURRET_MOTOR + " ");
    }

    private static void stopIfMoving(DcMotorEx motor) {
        if (motor.getPower() != 0) motor.setPower(0);
    }

    @Override
    public void stop() {
        for (DcMotorEx motor : motors) motor.setPower(0);
    }
}
