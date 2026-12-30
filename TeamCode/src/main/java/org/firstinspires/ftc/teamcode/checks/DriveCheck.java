package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.MatchMemory;
import org.firstinspires.ftc.teamcode.robot.Measured;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.shared.Pose;

/**
 * Measures how fast the robot drives, so it can drive itself well. Do "5 Position Check" first, because this
 * uses the position to measure the speed.
 *
 * THE ROBOT DRIVES BY ITSELF. It needs 5 feet of clear floor in front and 5 feet on its left.
 *
 *   HOLD A the whole time. Let go and it stops. Then put it back where it started before you hold A again,
 *   because it does that push over from the beginning.
 *
 * It does three things: forward and back, left and back, and a turn. Each time it pushes gently until
 * the robot starts to move, then goes at half power for a moment.
 */
@TeleOp(name = "6 Drive Check", group = "2 Tests")
public class DriveCheck extends OpMode {
    enum Way { FORWARD, LEFT, TURN }
    enum Step { START_MOVING, GO, STOP_MOVING, COME_BACK, REST }

    private static final double GO_POWER = 0.5;
    private static final double GO_SECONDS = 0.8;

    private Robot robot;
    private int way;                        // which of the three we're on. 3 means finished.
    private Step step = Step.REST;
    private final ElapsedTime inStep = new ElapsedTime();
    private double totalSpeed;
    private int readings;
    private final double[] startPower = new double[3];
    private final double[] topSpeed = new double[3];
    private String result = "";
    private boolean letGo;                  // they let go of A in the middle
    private double headingBefore;           // which way it faced before this push

    @Override
    public void init() {
        robot = new Robot(hardwareMap, "Drive Check");
        robot.turret.leaveAlone();
        // Wherever it is now is (0, 0). That isn't a real spot on the field, so TeleOp shouldn't use it later.
        robot.position.startAt(new Pose(0, 0, 0));
        MatchMemory.savedAtMillis = 0;
        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("THE ROBOT WILL DRIVE. On the floor, 5 feet clear in front and on its left. Press PLAY, then hold A."
                + (Settings.Position.CHECKED ? "" : "\nThis one also works before 5 Position Check."));
        robot.initTask(gamepad1, telemetry);
    }

    @Override
    public void loop() {
        robot.look();
        boolean moving = step != Step.REST;
        boolean a = gamepad1.a && !gamepad1.start;                 // START + A is for connecting a gamepad
        // Not poseGood, because a pod that counts backward does no harm here. It notices that by itself.
        if (a && moving && !robot.position.isWorking()) {
            stopEarly("Stopped. The Pinpoint says " + robot.position.getPinpointStatus() + "\nX is the forward pod's wire, Y is the other pod's. Is the robot on the floor?");
        }
        if (!a || way == 3) {
            if (moving && way < 3) letGo = true;
            robot.drivePowers(0, 0, 0);
            if (way < 3) goTo(Step.REST);
        } else {
            letGo = false;
            measure();
        }
        robot.act();
        show();
    }

    private void measure() {
        double seconds = inStep.seconds();
        switch (step) {
            case REST:
                push(0);
                headingBefore = robot.now.pose.heading;
                if (seconds > 0.5) goTo(Step.START_MOVING);
                break;

            case START_MOVING:
                double power = 0.15 * seconds;          // 0.15 more every second
                push(power);
                if (speed() > (way == 2 ? 0.15 : 2)) {
                    startPower[way] = power * 2 / 3;        // it takes less to keep going than to get going (0.2 and 0.3 on Dec 29)
                    totalSpeed = 0;
                    readings = 0;
                    goTo(Step.GO);
                } else if (speed() < (way == 2 ? -0.3 : -4)) {
                    // Either the wheels are wrong or the Pinpoint is. Only somebody who watched it can tell.
                    stopEarly("The position went the wrong way. Did the robot really go " + (way == 0 ? "FORWARD" : way == 1 ? "LEFT" : "AROUND TO THE LEFT")
                            + "? If it didn't, a wheel's name or REVERSED line in Settings is wrong. Run 1 Motor Check. If it did, do "
                            + (way == 2 ? "part 3" : "parts 1 and 2") + " of 5 Position Check.");
                } else if (way < 2 && robot.now.motion.speed() > 8 && Math.abs(speed()) < 2) {
                    stopEarly("The position went " + (way == 0 ? "sideways" : "forward or back") + ". Did the robot really go " + Way.values()[way]
                            + "? If it didn't, two wheel motors are plugged into each other's sockets. Run 1 Motor Check. If it did, the two pod wires are swapped on the Pinpoint.");
                } else if (power > 0.5) {
                    stopEarly("It didn't move at half power. Are the pods touching the floor? Do the wheels turn the right way?");
                }
                break;

            case GO:
                push(GO_POWER);
                // Four good wheels go pretty straight. With one backward or dead it swings around, and the numbers would be wrong.
                if (way == 0 && Math.abs(Pose.wrap(robot.now.pose.heading - headingBefore)) > Math.toRadians(20)) {
                    stopEarly("NOT SAVED. It turned when it should have gone straight. Is a wheel backward, or not running? Run 1 Motor Check.");
                    break;
                }
                if (seconds > GO_SECONDS - 0.2) {
                    totalSpeed += speed();
                    readings++;
                }
                if (seconds > GO_SECONDS) {
                    // The same rule Drive.setMotion() uses, turned around: power = speed / top speed + start power
                    double fullBattery = GO_POWER * robot.now.batteryVolts / 12;
                    topSpeed[way] = totalSpeed / readings / (fullBattery - startPower[way]);
                    goTo(Step.STOP_MOVING);
                }
                break;

            case STOP_MOVING:
                push(0);
                if (seconds > 0.5) goTo(Step.COME_BACK);
                break;

            case COME_BACK:
                push(-GO_POWER);
                if (seconds > GO_SECONDS) {
                    way++;
                    goTo(Step.REST);
                    if (way == 3) save();
                }
                break;
        }
    }

    private static final String TRY_AGAIN = "\nTo try again, press STOP, then INIT.";

    /** Something's wrong, so quit. */
    private void stopEarly(String why) {
        result = why + TRY_AGAIN;
        way = 3;
        robot.drivePowers(0, 0, 0);
    }

    private void push(double power) {
        robot.drivePowers(way == 0 ? power : 0, way == 1 ? power : 0, way == 2 ? power : 0);
    }

    private double speed() {
        double heading = robot.now.pose.heading;
        double vx = robot.now.motion.vx;
        double vy = robot.now.motion.vy;
        if (way == 0) return vx * Math.cos(heading) + vy * Math.sin(heading);
        if (way == 1) return -vx * Math.sin(heading) + vy * Math.cos(heading);
        return robot.now.motion.turn;
    }

    private void save() {
        // A saved number that's way too small would make the robot shove itself around way too hard, and way too big makes it weak.
        boolean possible = topSpeed[0] > 30 && topSpeed[1] > 20 && topSpeed[2] > 2 && topSpeed[0] < 90 && topSpeed[1] < 75 && topSpeed[2] < 9;
        if (!possible) {
            result = String.format(java.util.Locale.US, "NOT SAVED. Forward %.0f, sideways %.0f, turning %.1f can't be right. "
                    + "Did it bump into something? Does every wheel turn the right way?" + TRY_AGAIN, topSpeed[0], topSpeed[1], topSpeed[2]);
            return;
        }
        Measured.put("Drive.TOP_SPEED_FORWARD", topSpeed[0]);
        Measured.put("Drive.TOP_SPEED_SIDEWAYS", topSpeed[1]);
        Measured.put("Drive.TOP_SPEED_TURN", topSpeed[2]);
        Measured.put("Drive.START_POWER", startPower[0]);
        Measured.save();
        result = String.format(java.util.Locale.US,
                "DONE. Saved.\nTOP_SPEED_FORWARD = %.0f\nTOP_SPEED_SIDEWAYS = %.0f\nTOP_SPEED_TURN = %.1f\nSTART_POWER = %.3f",
                topSpeed[0], topSpeed[1], topSpeed[2], startPower[0]);
    }

    private void goTo(Step next) {
        if (next == step && next == Step.REST && !gamepad1.a) {
            inStep.reset();
            return;
        }
        step = next;
        inStep.reset();
    }

    private void show() {
        if (way < 3) telemetry.addLine("HOLD A. Let go to stop.   " + Way.values()[way] + "  " + step);
        if (letGo) telemetry.addLine("If it moved, PUT IT BACK where it started before you hold A again.");
        if (!robot.position.isWorking()) telemetry.addLine("The position isn't working. The Pinpoint says " + robot.position.getPinpointStatus());
        if (!result.isEmpty()) telemetry.addLine(result);
        telemetry.addData("Speed", "%.0f in/s forward and sideways, %.1f rad/s turning", robot.now.motion.speed(), robot.now.motion.turn);
        robot.showWarnings(telemetry);
    }

    @Override
    public void stop() {
        if (robot != null) robot.stop();
    }
}
