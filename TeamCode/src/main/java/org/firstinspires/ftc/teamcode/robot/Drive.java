package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.shared.Motion;

import java.util.List;

/**
 * The four mecanum wheels.
 *
 * Each wheel gets forward, plus or minus sideways, plus or minus turn. If that adds up to more
 * than full power, all four get scaled down together so the robot still goes the right way.
 */
public final class Drive {
    private final Motor leftFront;
    private final Motor leftBack;
    private final Motor rightFront;
    private final Motor rightBack;

    private double askedForward, askedLeft, askedTurn;      // the last powers, -1 to 1

    public Drive(HardwareMap hardwareMap, List<String> problems) {
        leftFront = new Motor(hardwareMap, Settings.Names.LEFT_FRONT, Settings.Names.LEFT_FRONT_REVERSED, false, problems);
        leftBack = new Motor(hardwareMap, Settings.Names.LEFT_BACK, Settings.Names.LEFT_BACK_REVERSED, false, problems);
        rightFront = new Motor(hardwareMap, Settings.Names.RIGHT_FRONT, Settings.Names.RIGHT_FRONT_REVERSED, false, problems);
        rightBack = new Motor(hardwareMap, Settings.Names.RIGHT_BACK, Settings.Names.RIGHT_BACK_REVERSED, false, problems);
    }

    /** Plain power, -1 to 1 each. Forward is out the front, left is out the left side, turn is counterclockwise. */
    public void setPowers(double forward, double left, double turn) {
        double biggest = Math.max(1, Math.abs(forward) + Math.abs(left) + Math.abs(turn));
        askedForward = forward / biggest;
        askedLeft = left / biggest;
        askedTurn = turn / biggest;
        leftFront.setPower((forward - left - turn) / biggest);
        leftBack.setPower((forward + left - turn) / biggest);
        rightFront.setPower((forward + left + turn) / biggest);
        rightBack.setPower((forward - left + turn) / biggest);
    }

    /**
     * Go this fast over the field. We know the top speeds, so 30 inches per second on a 75 inch
     * per second robot is 0.4 power, plus a little to beat friction, plus more if the battery is low.
     */
    public void setMotion(Motion wanted, double heading, double batteryVolts) {
        // Turn the field direction into the robot's own forward and left.
        double forwardSpeed = wanted.vx * Math.cos(heading) + wanted.vy * Math.sin(heading);
        double leftSpeed = -wanted.vx * Math.sin(heading) + wanted.vy * Math.cos(heading);

        double forward = forwardSpeed / Settings.Drive.TOP_SPEED_FORWARD;
        double left = leftSpeed / Settings.Drive.TOP_SPEED_SIDEWAYS;
        double turn = wanted.turn / Settings.Drive.TOP_SPEED_TURN;

        double total = Math.abs(forward) + Math.abs(left) + Math.abs(turn);
        if (total < 0.01) {
            stop();
            return;
        }
        double boost = boost(forward, left, turn);
        double battery = 12.0 / Math.max(9, batteryVolts);
        setPowers(forward * boost * battery, left * boost * battery, turn * boost * battery);
    }

    /**
     * Multiply three small powers by this and they're big enough to beat friction. Without it, the first part of the
     * stick does nothing. It fades in, so the robot doesn't buzz back and forth when it's almost still.
     */
    public static double boost(double forward, double left, double turn) {
        double total = Math.abs(forward) + Math.abs(left) + Math.abs(turn);
        return total < 0.001 ? 1 : 1 + Settings.Drive.START_POWER / total * Math.min(1, total / 0.04);
    }

    public void stop() {
        setPowers(0, 0, 0);
    }

    /** About how fast these powers move the robot over the field, once it's up to speed. Only a guess, for when the Pinpoint is quiet. */
    public Motion getExpectedMotion(double heading) {
        double forward = askedForward * Settings.Drive.TOP_SPEED_FORWARD;
        double left = askedLeft * Settings.Drive.TOP_SPEED_SIDEWAYS;
        return new Motion(forward * Math.cos(heading) - left * Math.sin(heading),
                forward * Math.sin(heading) + left * Math.cos(heading), askedTurn * Settings.Drive.TOP_SPEED_TURN);
    }

    /** How hard the wheels are working, 0 to 1. */
    public double getEffort() {
        return (Math.abs(leftFront.getPower()) + Math.abs(leftBack.getPower())
                + Math.abs(rightFront.getPower()) + Math.abs(rightBack.getPower())) / 4;
    }
}
