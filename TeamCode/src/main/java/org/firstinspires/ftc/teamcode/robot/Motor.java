package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.List;

/**
 * One motor. Does two things a normal DcMotorEx doesn't:
 *
 * 1. If the name isn't in the configuration, the robot still runs. This motor just does nothing,
 *    and the Driver Station shows a warning. One unplugged thing shouldn't stop a whole match.
 * 2. It only talks to the hub when the power really changes. Every message takes about 2 ms, so
 *    skipping the useless ones is the easiest way to make the loop faster. It still repeats itself
 *    a few times a second, in case a message got lost. Even a "stop" gets repeated, about twice a second.
 */
public final class Motor {
    /** Ignore power changes smaller than this. */
    private static final double SMALLEST_CHANGE = 0.005;
    private static final double REPEAT_SECONDS = 0.25;
    /** The SDK throws away the same power again for half a second, so repeating a stop sooner than that does nothing. */
    private static final double REPEAT_STOP_SECONDS = 0.55;

    private final DcMotorEx motor;
    private final ElapsedTime sinceSent = new ElapsedTime();
    private double power;

    /** How many times a hub went quiet and came back. Whatever we sent in between got lost, so every motor says it again. */
    private static int hubReturns = 0;
    private int returnsSeen = hubReturns;

    /** Robot calls this when a hub answers again after being quiet. */
    public static void hubCameBack() {
        hubReturns++;
    }

    public static int getHubReturns() {
        return hubReturns;
    }

    /**
     * @param name     the name in the configuration. Blank means the robot doesn't have this motor.
     * @param coast    true to let it spin down freely, false to brake when the power is 0
     * @param problems warnings get added to this list
     */
    public Motor(HardwareMap hardwareMap, String name, boolean reversed, boolean coast, List<String> problems) {
        motor = name.isEmpty() ? null : hardwareMap.tryGet(DcMotorEx.class, name);
        if (motor == null) {
            if (!name.isEmpty()) problems.add("No motor called \"" + name + "\" in the configuration");
            return;
        }
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(coast ? DcMotor.ZeroPowerBehavior.FLOAT : DcMotor.ZeroPowerBehavior.BRAKE);
        // Our own code controls the speed. If the hub did it too, it would hide the dip we count balls with.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void setPower(double newPower) {
        if (motor == null || Double.isNaN(newPower)) return;
        newPower = Math.max(-1, Math.min(1, newPower));
        boolean stopping = newPower == 0 && power != 0;
        boolean fullPower = Math.abs(newPower) == 1 && newPower != power;
        boolean timeToRepeat = sinceSent.seconds() > (power == 0 ? REPEAT_STOP_SECONDS : REPEAT_SECONDS);
        if (returnsSeen != hubReturns) {
            returnsSeen = hubReturns;
            timeToRepeat = true;
            // The SDK skips a power it already sent in the last half second, even if it got lost. So send a slightly
            // different one first. 0.0002 is too little to turn anything.
            motor.setPower(newPower == 0 ? 0.0002 : newPower * 0.99);
        }
        if (stopping || fullPower || timeToRepeat || Math.abs(newPower - power) >= SMALLEST_CHANGE) {
            motor.setPower(newPower);
            power = newPower;
            sinceSent.reset();
        }
    }

    public double getPower() {
        return power;
    }

    /** Where the encoder is, in ticks. 0 if there is no motor. */
    public double getTicks() {
        return motor == null ? 0 : motor.getCurrentPosition();
    }

    public double getTicksPerSecond() {
        return motor == null ? 0 : motor.getVelocity();
    }

    /** How much current it is pulling. This takes an extra 2 ms every time, so don't call it for fun. */
    public double getAmps() {
        return motor == null ? 0 : motor.getCurrent(CurrentUnit.AMPS);
    }

    public boolean isMissing() {
        return motor == null;
    }
}
