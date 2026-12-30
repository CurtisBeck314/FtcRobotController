package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.aim.OdometryCheck;
import org.firstinspires.ftc.teamcode.robot.MatchMemory;
import org.firstinspires.ftc.teamcode.robot.Measured;
import org.firstinspires.ftc.teamcode.robot.Position;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.Sticks;
import org.firstinspires.ftc.teamcode.shared.Pose;

/**
 * Checks the two odometry pods and fixes their numbers. Do the parts in order.
 *
 *   D-pad up/down   pick a part        A   start it, and A again when you're done
 *   Sticks          drive slowly       B   stop       (the same sticks as in TeleOp)
 *
 *   1. FORWARD   Press A, push or drive the robot straight forward about 2 feet, press A.
 *   2. LEFT      Press A, push or drive it straight left about 2 feet, press A.
 *   3. SPIN      Only after 1 and 2 both say GOOD. Clear floor. HOLD A. The robot turns on the spot 4 times and finds where the pods are.
 *                Do it twice. The second time shows how much better it got.
 *   4. TURNS     Back flat against a wall. Press A. Turn left 5 times or more. Back flat against the same
 *                wall. Press A.
 *   5. DRIFT     Push it into a corner. Press A. Drive around like a match for a minute. Push it into the
 *                same corner. Press A. It says how far off it is.
 */
@TeleOp(name = "5 Position Check", group = "2 Tests")
public class PositionCheck extends OpMode {
    enum Part { FORWARD, LEFT, SPIN, TURNS, DRIFT }

    private static final double SPIN_POWER = 0.45;
    private static final double SPIN_TURNS = 4;
    private static final double MM = 25.4;

    private Robot robot;
    private Position position;
    private Part part = Part.FORWARD;
    private boolean running;
    private String result = "";
    private final ElapsedTime sinceStart = new ElapsedTime();

    private Pose start;
    private double totalHeading;            // keeps counting past 180 degrees
    private double headingAtStart;
    private double lastHeading;
    private OdometryCheck.Spin spin;
    private OdometryCheck.Drift drift;
    private double mostX, leastX, mostY, leastY;
    private boolean forwardGood;
    private boolean leftGood;
    private double drove;                   // how many inches the sticks sent it the right way. Less than 0 is the wrong way for this part
    private boolean pushed;                 // somebody used the stick since A
    private String before = "";             // what the screen said before that A

    @Override
    public void init() {
        robot = new Robot(hardwareMap, "Position Check");
        robot.turret.leaveAlone();
        position = robot.position;
        // Wherever it is now is (0, 0). That isn't a real spot on the field, so TeleOp shouldn't use it later.
        position.startAt(new Pose(0, 0, 0));
        MatchMemory.savedAtMillis = 0;
        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Leave the robot still for a second, then press PLAY. It only moves by itself in part 3, while you hold A.");
        robot.initTask(gamepad1, telemetry);
    }

    @Override
    public void start() {
        Robot.forgetPresses(gamepad1);
        Robot.forgetPresses(gamepad2);
    }

    @Override
    public void loop() {
        robot.look();
        Pose pose = position.getPose();
        totalHeading += Pose.wrap(pose.heading - lastHeading);
        lastHeading = pose.heading;

        boolean a = gamepad1.aWasPressed() && !gamepad1.start;     // START + A is for connecting a gamepad
        if (Robot.circleWasPressed(this)) running = false;
        if (!running) {
            int which = part.ordinal();
            if (gamepad1.dpadUpWasPressed()) which = Math.max(0, which - 1);
            if (gamepad1.dpadDownWasPressed()) which = Math.min(Part.values().length - 1, which + 1);
            part = Part.values()[which];
            if (a) begin(pose);
        } else if (part == Part.SPIN) {
            spinPart(pose);
        } else {
            if (part == Part.DRIFT) drift.add(robot.now.time, new Pose(pose.x, pose.y, totalHeading));
            double stick = part == Part.FORWARD ? Sticks.forward(gamepad1) : part == Part.LEFT ? Sticks.left(gamepad1) : 0;
            if (Math.abs(stick) > 0.1) drove += Math.signum(stick) * robot.now.motion.speed() * robot.getDt();
            pushed |= Math.abs(Sticks.forward(gamepad1)) + Math.abs(Sticks.left(gamepad1)) > 0.2;
            boolean still = (part == Part.FORWARD || part == Part.LEFT) && !pushed && pose.distanceTo(start) < 1;
            if (a && !still) {
                finish(pose);
            } else if (a && sinceStart.seconds() > 1) {         // they pressed A twice, and that hid the last result
                running = false;
                result = before.isEmpty() ? "It didn't move. Press A, then drive it with the stick." : before;
            }
        }

        if (running && part == Part.SPIN) robot.drivePowers(0, 0, SPIN_POWER);
        else robot.drivePowers(0.4 * Sticks.forward(gamepad1), 0.4 * Sticks.left(gamepad1), 0.4 * Sticks.turn(gamepad1));
        robot.act();
        show(pose);
    }

    private void begin(Pose pose) {
        if (position.isMissing()) return;
        if (part == Part.SPIN && !(forwardGood && leftGood)) {
            // With a pod counting backward, the spin would find a pod spot that's a mirror image, and look perfect.
            result = "Do parts 1 and 2 first, until both say GOOD.";
            return;
        }
        position.moveTo(pose);              // if it got lost in the last try, it works again now
        running = true;
        before = result;
        result = "";
        start = pose;
        headingAtStart = totalHeading;
        sinceStart.reset();
        drove = 0;
        pushed = false;
        spin = new OdometryCheck.Spin();
        mostX = leastX = pose.x;
        mostY = leastY = pose.y;
        drift = new OdometryCheck.Drift();
        drift.begin(robot.now.time, new Pose(pose.x, pose.y, totalHeading));
    }

    private void finish(Pose pose) {
        running = false;
        // How far it went, along the way the robot was facing when we started.
        double dx = pose.x - start.x;
        double dy = pose.y - start.y;
        double forward = dx * Math.cos(start.heading) + dy * Math.sin(start.heading);
        double left = -dx * Math.sin(start.heading) + dy * Math.cos(start.heading);
        switch (part) {
            case FORWARD:
                checkPod("forward", forward, left, "Position.FORWARD_POD_REVERSED", Settings.Position.FORWARD_POD_REVERSED);
                break;
            case LEFT:
                checkPod("left", left, forward, "Position.SIDEWAYS_POD_REVERSED", Settings.Position.SIDEWAYS_POD_REVERSED);
                break;
            case TURNS:
                finishTurns();
                break;
            case DRIFT:
                result = drift.report();
                break;
            default:
        }
    }

    private void checkPod(String way, double right, double wrong, String setting, boolean reversedNow) {
        String no = "";
        if (!position.isWorking()) {
            no = position.getProblem();
        } else if (Math.abs(totalHeading - headingAtStart) > Math.toRadians(45)) {
            no = "The robot turned on the way. Turn it the way it should go first, and press A after that.";
        } else if (drove < -3) {      // or the good pod would get flipped, and every program would drive the wrong way
            no = part == Part.FORWARD ? "You drove it BACKWARD. Its front is the intake." : "You drove it to its RIGHT. Its left is on your left when you stand behind it.";
        } else if (drove < 3 && Math.abs(right) + Math.abs(wrong) > 6) {
            no = "It moved, but not with the stick. Don't push it by hand, because then I can't tell which way it went.";
        } else if (right >= 6 && (right < 18 || right > 30)) {
            no = String.format(java.util.Locale.US, "It saw %.1f inches, and it should be about 24. Did it really go 24? Then that pod slips, or FOUR_BAR_PODS is wrong.", right);
        }
        if (!no.isEmpty()) {
            if (part == Part.FORWARD) forwardGood = false;
            else leftGood = false;
            Measured.set("Position.CHECKED", false);
            result = "NOT GOOD. " + no + " Then do this part again.";
            return;
        }
        boolean good = right >= 6;
        if (part == Part.FORWARD) forwardGood = good;
        else leftGood = good;
        // Both pods count the right way, so the robot can be trusted to drive itself now. If one just went wrong, it can't
        // be trusted anymore, even if it was good last time.
        if (good) Measured.set(setting, reversedNow);       // so Measured notices if somebody edits it later
        if (forwardGood && leftGood) Measured.set("Position.CHECKED", true);
        else if (!good) Measured.set("Position.CHECKED", false);
        if (Math.abs(right) < 6 && Math.abs(wrong) > 6) {
            result = "The other pod moved. Did the robot go the way you pushed? Then the two pod wires are swapped on the Pinpoint. Swap them and start over. "
                    + "If it went sideways instead, two wheel motors are swapped. Run 1 Motor Check.";
        } else if (Math.abs(right) < 6) {
            result = String.format(java.util.Locale.US, "It only saw %.1f inches. Is the pod touching the floor? Is its wire in?", right);
        } else if (right < 0) {
            Measured.set(setting, !reversedNow);
            position.setUp();
            result = "It counted backward, so I flipped " + setting + ". Do this part once more to make sure.";
        } else {
            result = String.format(java.util.Locale.US, "GOOD. It saw %.1f inches %s. Does that match a tape measure? "
                    + "If it's way off, change FOUR_BAR_PODS.", right, way);
        }
    }

    private void spinPart(Pose pose) {
        double turns = Math.abs(totalHeading - headingAtStart) / (2 * Math.PI);
        if (!gamepad1.a) {
            running = false;
            result = "Hold A until it's done.";
            return;
        }
        if (sinceStart.seconds() > 2 && turns < 0.1) {
            running = false;
            result = "It isn't turning, or the Pinpoint isn't noticing.";
            return;
        }
        if (turns > 0.1 && totalHeading < headingAtStart) {
            // It would find a pod spot that's a mirror image, look perfect, and then steer the wrong way in every program.
            running = false;
            forwardGood = leftGood = false;
            Measured.set("Position.CHECKED", false);
            result = "It should turn left, but the Pinpoint says right. If it really turned left, the Pinpoint is upside down. "
                    + "Mount it the other way up. If it turned right, run 1 Motor Check. Then do parts 1, 2 and 3 again.";
            return;
        }
        // The first bit has the robot lurching, so skip it.
        if (turns > 0.25) {
            spin.add(new Pose(pose.x, pose.y, totalHeading));
            mostX = Math.max(mostX, pose.x);
            leastX = Math.min(leastX, pose.x);
            mostY = Math.max(mostY, pose.y);
            leastY = Math.min(leastY, pose.y);
        } else {
            mostX = leastX = pose.x;
            mostY = leastY = pose.y;
        }
        if (turns < SPIN_TURNS) return;

        running = false;
        double wander = Math.hypot(mostX - leastX, mostY - leastY);
        double leftMm = spin.newXOffset(Settings.Position.FORWARD_POD_LEFT_MM / MM) * MM;
        double forwardMm = spin.newYOffset(Settings.Position.SIDEWAYS_POD_FORWARD_MM / MM) * MM;
        if (Math.abs(leftMm) > 230 || Math.abs(forwardMm) > 230) {
            result = "That would put a pod outside the robot, so something's wrong. Do parts 1 and 2 first.";
            return;
        }
        Measured.put("Position.FORWARD_POD_LEFT_MM", leftMm);
        Measured.put("Position.SIDEWAYS_POD_FORWARD_MM", forwardMm);
        Measured.save();
        position.setUp();
        result = String.format(java.util.Locale.US, "While turning, the position wandered %.1f inches (under 2 is good).\n"
                        + "FORWARD_POD_LEFT_MM = %.0f, SIDEWAYS_POD_FORWARD_MM = %.0f (saved)\nCheck those with a ruler. Do it again to see if it wanders less.",
                wander, leftMm, forwardMm);
    }

    private void finishTurns() {
        double turned = totalHeading - headingAtStart;
        int wholeTurns = (int) Math.round(turned / (2 * Math.PI));
        if (Math.abs(wholeTurns) < 5) {
            result = "Turn at least 5 whole times.";
            return;
        }
        double scale = OdometryCheck.headingScale(headingAtStart, totalHeading, wholeTurns);
        double off = Math.toDegrees(turned - wholeTurns * 2 * Math.PI);
        if (Math.abs(scale - 1) > 0.01) {       // the factory already sets it closer than that
            result = String.format(java.util.Locale.US, "Off by %.0f degrees. That's too much to be right. Was the robot flat on the wall both times?", off);
            return;
        }
        double old = position.getYawScale();
        Measured.set("Position.YAW_SCALE", old * scale);
        position.setUp();
        result = String.format(java.util.Locale.US, "After %d turns it was off by %.1f degrees.\nYAW_SCALE = %.5f (saved)",
                wholeTurns, off, Settings.Position.YAW_SCALE);
    }

    private void show(Pose pose) {
        for (Part each : Part.values()) telemetry.addLine((each == part ? "> " : "   ") + (each.ordinal() + 1) + ". " + each);
        String what = "";
        switch (part) {
            case FORWARD:
                what = running ? "Drive it straight FORWARD exactly 24 inches with the stick, then press A." : "Press A, then drive the robot straight forward 24 inches with the stick.";
                break;
            case LEFT:
                what = running ? "Drive it straight to ITS OWN LEFT exactly 24 inches with the stick (your left when you stand behind it), then press A." : "Press A, then drive the robot straight to its own left 24 inches with the stick.";
                break;
            case SPIN:
                what = running ? "Keep holding A." : "THE ROBOT WILL SPIN. Hold A until it stops.";
                break;
            case TURNS:
                what = running ? "Turn LEFT 5 or more whole times. Back flat on the same wall. Press A." : "Back flat against a wall, then press A.";
                break;
            case DRIFT:
                what = running ? "Drive around for a minute. Push it back into the same corner. Press A." : "Push it into a corner, then press A.";
                break;
        }
        telemetry.addLine(what);
        telemetry.addData("x forward", "%.1f in", pose.x);
        telemetry.addData("y left", "%.1f in", pose.y);
        telemetry.addData("heading left", "%.1f degrees", Math.toDegrees(totalHeading));
        telemetry.addData("Pinpoint", position.getStatus());
        if (!result.isEmpty()) telemetry.addLine(result);
        robot.showWarnings(telemetry);
    }

    @Override
    public void stop() {
        if (robot != null) robot.stop();
    }
}
