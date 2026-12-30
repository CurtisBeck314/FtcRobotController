package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.Measured;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.ServoPower;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Run this first. It finds every motor and servo on the robot by itself, so it works no matter what they're
 * called, and it's how we learn the names.
 *
 * ROBOT UP ON BLOCKS.
 *
 *   D-pad up/down     pick a motor or a servo
 *   Hold A            run it forward, gently
 *   Hold B            run it backward
 *   D-pad left/right  how much power the motors get (starts at 0.4)
 *   Y                 go to the sensor page, and back again
 *
 * Nothing moves unless you're holding A or B.
 *
 * MOTORS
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
 *
 * NO BALLS IN IT. A motor that's stuck at part power can make its hub stop answering. So a stuck one gets turned off after
 * half a second, until you let go.
 *
 * SERVOS
 *   "Trigger"            A opens it, B closes it. ("Trigger Setup" changes how far.)
 *   any other servo      A goes to 0.55, B goes to 0.45. The first press can be a bigger jump, because we don't
 *                        know where the servo was. FINGERS OUT.
 *   a spinning servo     A short, gentle nudge each time you press. A is forward, B is backward. If two of them
 *                        turn the turret, write down which way it goes on A for each one. If they don't match,
 *                        one of them has to be reversed before they can both run.
 * When you let go, a servo goes limp.
 *
 * THE SENSOR PAGE (Y)
 * Shows every encoder, analog input and digital input, live. Nothing can move on this page. Turn the turret by hand
 * from one side to the other. If something measures the turret, it gets a >> in front.
 *   - If it's a motor's ticks that change, the turret's encoder is plugged into that motor's port.
 *   - If nothing changes, nothing measures the turret, or its wire goes to a port with no name in the configuration.
 * Wait until all the wheels have stopped before you open it. Press Y twice to start over.
 */
@TeleOp(name = "1 Motor Check", group = "2 Tests")
public class MotorCheck extends OpMode {
    private final List<DcMotorEx> motors = new ArrayList<>();
    private final List<Servo> servos = new ArrayList<>();
    private final List<CRServo> spinners = new ArrayList<>();       // servos that keep spinning, like a motor
    /** Everything you can pick: first the motors, then the servos, then the spinning servos. */
    private final List<String> names = new ArrayList<>();
    private final List<String> results = new ArrayList<>();
    private final List<String> others = new ArrayList<>();
    private int picked;
    private double power = LEAST_POWER;
    private double startTicks;
    private boolean wasRunning;
    private double topAmps;
    private double topSpeed;
    private final ElapsedTime running = new ElapsedTime();
    private final ElapsedTime sinceRunning = new ElapsedTime();

    /** Our motors need 0.3 to get going. One that gets power and stands still can make the Expansion Hub stop answering. */
    private static final double LEAST_POWER = 0.4;
    /** Ticks per second. Slower than this and pulling hard means stuck. A free motor does about 1000, even at the least power. */
    private static final double STUCK_SPEED = 100;
    /** How long the turret motor may run each time, in seconds. */
    private static final double TURRET_NUDGE = 0.2;
    /** The same for a spinning servo, because it might turn the turret too. */
    private static final double SPINNER_NUDGE = 0.3;
    private static final double SPINNER_POWER = 0.15;
    private boolean nudged;

    private static final String TRIGGER_NAME = "Trigger";
    /** Where any other servo goes. It's a small step, because we don't know what's attached to it. */
    private static final double SERVO_ON_A = 0.55;
    private static final double SERVO_ON_B = 0.45;

    // ---- the sensor page. The lists go in this order: motors, then analog inputs, then digital inputs.
    private final List<AnalogInput> analogs = new ArrayList<>();
    private final List<DigitalChannel> digitals = new ArrayList<>();
    private final List<String> sensorNames = new ArrayList<>();
    private boolean sensorPage;
    private double[] atStart;           // what each one said when the page was opened
    private double[] mostChange;        // the farthest it has been from that
    /** Smaller changes than these are just noise. */
    private static final double ENOUGH_TICKS = 5;
    private static final double ENOUGH_VOLTS = 0.1;

    @Override
    public void init() {
        Measured.load();        // the trigger's two places
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);

        motors.addAll(inOrder(hardwareMap.getAll(DcMotorEx.class)));
        for (DcMotorEx motor : motors) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            names.add(nameOf(motor) + "   (" + placeOf(motor) + ")");
            sensorNames.add(nameOf(motor));
            if (isTurret(names.size() - 1)) motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        // We don't tell the servos anything here, because that could make them move.
        servos.addAll(inOrder(hardwareMap.getAll(Servo.class)));
        for (Servo servo : servos) names.add(nameOf(servo) + "   (servo, " + placeOf(servo) + ")");
        for (CRServo spinner : inOrder(hardwareMap.getAll(CRServo.class))) if (mayRun(spinner)) spinners.add(spinner);
        for (CRServo spinner : spinners) names.add(nameOf(spinner) + "   (spinning servo, " + placeOf(spinner) + ")");
        for (int i = 0; i < names.size(); i++) results.add("");

        analogs.addAll(inOrder(hardwareMap.getAll(AnalogInput.class)));
        for (AnalogInput analog : analogs) {
            sensorNames.add(nameOf(analog));
            others.add("analog input  " + nameOf(analog));
        }
        digitals.addAll(inOrder(hardwareMap.getAll(DigitalChannel.class)));
        for (DigitalChannel digital : digitals) {
            sensorNames.add(nameOf(digital));
            others.add("digital input  " + nameOf(digital));
        }
        for (GoBildaPinpointDriver pinpoint : hardwareMap.getAll(GoBildaPinpointDriver.class)) {
            others.add("pinpoint  " + nameOf(pinpoint));
        }
        telemetry.setMsTransmissionInterval(100);
    }

    /** Sorts them by the port they're plugged into. */
    private <T extends HardwareDevice> List<T> inOrder(List<T> devices) {
        List<T> sorted = new ArrayList<>(devices);
        Collections.sort(sorted, (one, other) -> placeOf(one).compareTo(placeOf(other)));
        return sorted;
    }

    /** A turret servo that's switched off in Settings has its gear off. It must never get any power, so it isn't in the list. */
    private boolean mayRun(CRServo spinner) {
        String name = nameOf(spinner);
        if (name.equals(Settings.Names.TURRET_SPIN_1)) return Settings.Turret.USE_SERVO_1;
        if (name.equals(Settings.Names.TURRET_SPIN_2)) return Settings.Turret.USE_SERVO_2;
        return true;
    }

    private String nameOf(HardwareDevice device) {
        StringBuilder all = new StringBuilder();
        for (String name : hardwareMap.getNamesOf(device)) all.append(all.length() > 0 ? " / " : "").append(name);
        return all.toString();
    }

    private static String placeOf(HardwareDevice device) {
        return device.getConnectionInfo().replace("USB (embedded); ", "");
    }

    @Override
    public void init_loop() {
        telemetry.addLine("ROBOT UP ON BLOCKS, NO BALLS IN IT, then press PLAY.");
        telemetry.addLine("Found: motors " + motors.size() + ", servos " + servos.size() + ", spinning servos " + spinners.size());
        for (String name : names) telemetry.addLine("  " + name);
        for (String other : others) telemetry.addLine("  " + other);
    }

    @Override
    public void start() {
        Robot.forgetPresses(gamepad1);
        // Without this, a hub gives its servos no power until the first press, and the nudge is over before the servo wakes up.
        for (CRServo spinner : spinners) ServoPower.turnOn(hardwareMap, spinner);
    }

    @Override
    public void loop() {
        if (gamepad1.yWasPressed()) {
            sensorPage = !sensorPage;
            if (sensorPage) rememberSensors();
            Robot.forgetPresses(gamepad1);      // so D-pad presses from one page don't count on the other
        }
        // START + A and START + B are for connecting a gamepad.
        boolean forward = gamepad1.a && !gamepad1.start;
        boolean backward = gamepad1.b && !gamepad1.start && !forward;
        boolean run = (forward || backward) && !sensorPage && !names.isEmpty();
        // The turret can rip its wires if it keeps going, so it only gets a nudge.
        if (wasRunning && running.seconds() > longestRun()) nudged = true;
        if (wasRunning && isStuck()) nudged = true;
        if (!run) nudged = false;
        if (nudged) run = false;

        if (!run && !wasRunning && !sensorPage && !names.isEmpty()) {
            if (gamepad1.dpadUpWasPressed()) picked = (picked + names.size() - 1) % names.size();
            if (gamepad1.dpadDownWasPressed()) picked = (picked + 1) % names.size();
        }
        boolean canChangePower = !sensorPage && isMotor(picked);        // only while the power is on the screen
        if (gamepad1.dpadLeftWasPressed() && canChangePower) power = Math.max(LEAST_POWER, power - 0.1);
        if (gamepad1.dpadRightWasPressed() && canChangePower) power = Math.min(1.0, power + 0.1);

        if (run && !wasRunning) running.reset();
        if (run) sinceRunning.reset();

        if (!sensorPage) telemetry.addLine("D-pad picks. Hold A (cross) forward, B (circle) backward. Y (triangle) = sensor page.");
        motorTask(run, forward);
        servoTask(run, forward);
        spinnerTask(run, forward);
        wasRunning = run;
        if (sensorPage) showSensors();
        else showList();
    }

    /** The most seconds the picked one may run each time you press. */
    private double longestRun() {
        if (isTurret(picked)) return TURRET_NUDGE;
        if (isSpinner(picked)) return SPINNER_NUDGE;
        return Double.POSITIVE_INFINITY;
    }

    /** It pulls hard and nothing turns. (With no encoder wire a motor that turns fine doesn't pull this hard.) */
    private boolean isStuck() {
        if (!isMotor(picked) || running.seconds() < 0.5) return false;
        DcMotorEx motor = motors.get(picked);
        boolean stuck = Math.abs(motor.getVelocity()) < STUCK_SPEED && motor.getCurrent(CurrentUnit.AMPS) > 6 * power;
        if (stuck) results.set(picked, "STUCK, so it's off. Let go and look what's in the way. Is a ball in it?");
        return stuck;
    }

    private void motorTask(boolean run, boolean forward) {
        for (int i = 0; i < motors.size(); i++) {
            if (!run || i != picked) stopIfMoving(motors.get(i));
        }
        if (!isMotor(picked) || sensorPage) return;

        DcMotorEx motor = motors.get(picked);
        double ticks = motor.getCurrentPosition();
        if (run && !wasRunning) {
            startTicks = ticks;
            topAmps = 0;
            topSpeed = 0;
        }
        if (run) motor.setPower(forward ? power : -power);

        double speed = motor.getVelocity();
        double amps = motor.getCurrent(CurrentUnit.AMPS);
        if (run && running.seconds() > (isTurret(picked) ? 0.1 : 0.4)) {
            // Skip the first moment, because every motor pulls hard while it starts.
            topAmps = Math.max(topAmps, amps);
            topSpeed = Math.max(topSpeed, Math.abs(speed));
            double moved = (ticks - startTicks) * (forward ? 1 : -1);
            String encoder = Math.abs(moved) < 5 ? "NOT MOVING" : (moved > 0 ? "OK"
                    : isTurret(picked) ? "BACKWARD (swap its two power wires)" : "BACKWARD (that's fine)");
            results.set(picked, String.format(Locale.US, "encoder %s, %.0f ticks/s, %.1f A at %.1f power",
                    encoder, topSpeed, topAmps, power));
        }
        telemetry.addData("Power", "%.1f", power);
        telemetry.addData("Now", "%.0f ticks, %.0f ticks/s, %.2f A", ticks, speed, amps);
    }

    private void servoTask(boolean run, boolean forward) {
        if (!isServo(picked)) return;
        Servo servo = servos.get(picked - motors.size());
        boolean trigger = nameOf(servo).equalsIgnoreCase(TRIGGER_NAME);
        if (run) {
            double position = forward ? SERVO_ON_A : SERVO_ON_B;
            if (trigger) position = forward ? Settings.Trigger.OPEN : Settings.Trigger.CLOSED;
            servo.setPosition(position);
            String gate = !trigger ? "" : (forward ? " (open)" : " (closed)");
            results.set(picked, String.format(Locale.US, "went to %.2f", position) + gate);
        } else if (wasRunning) {
            goLimp(servo);
        }
    }

    private void spinnerTask(boolean run, boolean forward) {
        if (isSpinner(picked)) {
            CRServo spinner = spinners.get(picked - motors.size() - servos.size());
            if (run) {
                spinner.setPower(forward ? SPINNER_POWER : -SPINNER_POWER);
                results.set(picked, "got a nudge " + (forward ? "forward" : "backward"));
            } else if (wasRunning) {
                spinner.setPower(0);
            }
        }
        // Once they've had time to stop, let them go limp, so you can turn the turret by hand.
        if (!run && sinceRunning.seconds() > 0.3) {
            for (CRServo spinner : spinners) goLimp(spinner);
        }
    }

    private void showList() {
        if (names.isEmpty()) {
            telemetry.addLine("No motors or servos in this configuration. Check the active configuration on the Driver Station.");
            return;
        }
        telemetry.addLine("Motors with REVERSED = true in Settings (like the left wheels) go backward on A here. That's right.");
        for (int i = 0; i < names.size(); i++) {
            telemetry.addLine((i == picked ? "> " : "   ") + names.get(i));
            if (!results.get(i).isEmpty()) telemetry.addLine("        " + results.get(i));
        }
    }

    // ---- the sensor page ----

    private double readSensor(int which) {
        if (which < motors.size()) return motors.get(which).getCurrentPosition();
        which -= motors.size();
        if (which < analogs.size()) return analogs.get(which).getVoltage();
        which -= analogs.size();
        return digitals.get(which).getState() ? 1 : 0;
    }

    private void rememberSensors() {
        atStart = new double[sensorNames.size()];
        mostChange = new double[sensorNames.size()];
        for (int i = 0; i < atStart.length; i++) atStart[i] = readSensor(i);
    }

    private void showSensors() {
        List<String> lines = new ArrayList<>();
        String changed = "";
        for (int i = 0; i < sensorNames.size(); i++) {
            double now = readSensor(i);
            mostChange[i] = Math.max(mostChange[i], Math.abs(now - atStart[i]));

            String says;
            boolean enough;
            if (i < motors.size()) {
                says = String.format(Locale.US, "%.0f ticks, changed %.0f", now, mostChange[i]);
                enough = mostChange[i] >= ENOUGH_TICKS;
            } else if (i < motors.size() + analogs.size()) {
                says = String.format(Locale.US, "%.2f volts, changed %.2f", now, mostChange[i]);
                enough = mostChange[i] >= ENOUGH_VOLTS;
            } else {
                says = now == 1 ? "true" : "false";
                enough = mostChange[i] > 0;
            }
            lines.add((enough ? ">> " : "   ") + sensorNames.get(i) + "   " + says);
            if (enough) changed += "  " + sensorNames.get(i);
        }
        telemetry.addLine("SENSOR PAGE. Nothing moves here. Y (triangle) = go back. Y twice = start over.");
        telemetry.addLine("Turn the turret by hand and see what changes.");
        telemetry.addLine(changed.isEmpty() ? "Nothing has changed yet." : "CHANGED:" + changed);
        for (String line : lines) telemetry.addLine(line);
        telemetry.addLine("Found: motors " + motors.size() + ", analog inputs " + analogs.size() + ", digital inputs " + digitals.size());
        telemetry.addLine("A port only shows up here if it has a name in the configuration.");
    }

    // ---- little helpers ----

    private boolean isMotor(int which) {
        return which < motors.size();
    }

    private boolean isServo(int which) {
        return which >= motors.size() && which < motors.size() + servos.size();
    }

    private boolean isSpinner(int which) {
        return which >= motors.size() + servos.size() && which < names.size();
    }

    private boolean isTurret(int which) {
        return isMotor(which) && !Settings.Names.TURRET_MOTOR.isEmpty() && names.get(which).startsWith(Settings.Names.TURRET_MOTOR + " ");
    }

    private static void stopIfMoving(DcMotorEx motor) {
        if (motor.getPower() != 0) motor.setPower(0);
    }

    /** Turns the servo's signal off, so it stops pushing. */
    private static void goLimp(HardwareDevice servo) {
        if (servo instanceof PwmControl) ((PwmControl) servo).setPwmDisable();
    }

    @Override
    public void stop() {
        for (DcMotorEx motor : motors) motor.setPower(0);
        servoTask(false, false);
        if (wasRunning && isSpinner(picked)) spinners.get(picked - motors.size() - servos.size()).setPower(0);
    }
}
