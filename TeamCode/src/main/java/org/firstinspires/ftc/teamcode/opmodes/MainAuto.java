package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.ParkPath;
import org.firstinspires.ftc.teamcode.robot.PathFollower;
import org.firstinspires.ftc.teamcode.robot.PodCheck;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.Shooting;
import org.firstinspires.ftc.teamcode.robot.SimpleAim;
import org.firstinspires.ftc.teamcode.shared.Alliance;
import org.firstinspires.ftc.teamcode.shared.HiveSide;
import org.firstinspires.ftc.teamcode.shared.Pose;

import java.util.ArrayList;
import java.util.List;

/**
 * Autonomous. One program for both colors, from very simple to ambitious.
 *
 * After INIT, pick with gamepad 1. Then take your hands off it before the match starts:
 *   X / B            blue / red
 *   D-pad up/down    how much to do (the Plan)
 *   D-pad left/right how many seconds to wait first
 *   A (hold it)      the turret is facing the front right now (only if there's a turret motor)
 *   Y                shoot FIRST (we make the first tip) or SECOND (our partner does). The robot can't see
 *                    the hive tip, so SECOND also sets a wait. Agree on the seconds with your partner.
 *
 * It's a list of steps, done one at a time. planSteps() below is the part to read and change.
 * Every step has a time limit, so one stuck step can't eat the whole 30 seconds.
 *
 * Put the robot at its start spot, sitting still, before pressing INIT. The turret has to face the front too. (With a
 * turret motor, only the first time after turning the robot on.) When you press INIT the trigger closes, and nothing
 * else moves.
 */
@Autonomous(name = "Auto", group = "0 Match", preselectTeleOp = "TeleOp")
public class MainAuto extends OpMode {

    enum Plan {
        LEAVE("Leave the wall (3 points)"),
        SHOOT_LEAVE("Shoot 4, leave (23)"),
        SHOOT_PARK("Shoot 4, leave, park (28)"),
        SHOOT_GARDEN_PARK("Shoot 4, get 4 from the garden, shoot them, park (only when we shoot FIRST)"),
        SHOOT_GARDEN_FLOOR_PARK("Shoot 4, 4 from the garden, 4 off the floor, park (only when we shoot FIRST)");

        final String words;

        Plan(String words) {
            this.words = words;
        }
    }

    /** One thing to do. run() gets called every loop until it returns true, or the time limit runs out. */
    private static final class Step {
        final String name;
        final double timeLimit;
        final Action action;

        Step(String name, double timeLimit, Action action) {
            this.name = name;
            this.timeLimit = timeLimit;
            this.action = action;
        }
    }

    interface Action {
        boolean run();
    }

    private static final String GARDEN = "Go to the garden";
    private static final String FLOOR = "Go back for the ones on the floor";

    private Robot robot;
    private final List<Step> steps = new ArrayList<>();
    private int stepNumber;
    private final ElapsedTime match = new ElapsedTime();
    private final ElapsedTime inStep = new ElapsedTime();
    private final ElapsedTime sinceText = new ElapsedTime();

    // What was picked on the gamepad. "static" so it remembers from last time.
    private static Alliance alliance = Alliance.RED;
    private static Plan plan = Plan.SHOOT_PARK;
    private static int waitSeconds = 0;
    private static boolean shootFirst = true;

    private Pose start;
    private boolean headedToPark;
    private boolean finished;
    private boolean leftBlind;                      // we drove away from the wall without a position
    private final ElapsedTime blindFor = new ElapsedTime();
    private final PodCheck podCheck = new PodCheck();
    private Pose holdSpot;                          // where we stand while shooting
    private int ballsBefore;                        // how many we had when this step started
    private int shotsBefore;                        // and how many shots we had counted

    // ------------------------------------------------------------------ the plan: read this part first

    private void planSteps() {
        steps.clear();

        if (waitSeconds > 0) add("Wait", waitSeconds, () -> false);

        if (plan == Plan.LEAVE) {
            add("Leave", 4, driveTo(leaveSpot()));
            return;
        }

        add("Shoot 4", 7, this::shootAll);

        if (plan == Plan.SHOOT_LEAVE) {
            add("Leave", 4, driveTo(leaveSpot()));
            return;
        }

        if (plan != Plan.SHOOT_PARK && shootFirst) {
            add(GARDEN, 4, driveTo(spot(Settings.Auto.GARDEN_FROM_X, Settings.Auto.GARDEN_Y, 180)));
            add("Pick up", 3, pickUpTo(spot(Settings.Auto.GARDEN_TO_X, Settings.Auto.GARDEN_Y, 180)));
            shootOnTheOtherSide();
        }

        // The hive needs 8 to tip again, and the garden only has 4. So get the ones that fell out when it tipped.
        if (plan == Plan.SHOOT_GARDEN_FLOOR_PARK && shootFirst) {
            double[][] sweep = Settings.Auto.SWEEP;
            add(FLOOR, 6, driveTo(
                    spot(Settings.Auto.LANE_X, 26, 0),
                    spot(Settings.Auto.LANE_X, -42, 0),
                    spot(sweep[0])));
            for (int i = 1; i < sweep.length; i++) add("Pick up off the floor", 3, pickUpTo(spot(sweep[i])));
            shootOnTheOtherSide();
        }

        addPark();
    }

    /** Around the hive, to the end that's up after the first tip. */
    private void shootOnTheOtherSide() {
        add("Go to the other side", 6, driveTo(
                spot(Settings.Auto.LANE_X, -42, 90),
                spot(Settings.Auto.LANE_X, 26, 0),
                spot(Settings.Auto.SECOND_SHOT)));
        add("Shoot 4 more", 6, this::shootAll);
    }

    /** Adds the drive to our loading zone, going around the hive if it's in the way. */
    private void addPark() {
        steps.add(new Step("Park", 10, new Action() {
            private Action drive;

            @Override
            public boolean run() {
                headedToPark = true;
                // Work out the way there when the step starts, because we might be anywhere.
                if (drive == null) drive = follow(ParkPath.from(robot.now.pose, alliance));
                return drive.run();
            }
        }));
    }

    private Pose leaveSpot() {
        double[] from = shootFirst ? Settings.Auto.START_FIRST : Settings.Auto.START_SECOND;
        double awayFromWall = from[1] < 0 ? 12 : -12;
        return spot(from[0], from[1] + awayFromWall, from[2]);
    }

    // ------------------------------------------------------------------ the building blocks

    private void add(String name, double timeLimit, Action action) {
        steps.add(new Step(name, timeLimit, action));
    }

    /** A spot on the field, typed for red. Gets turned around if we're blue. */
    private Pose spot(double x, double y, double degrees) {
        Pose red = Pose.degrees(x, y, degrees);
        return alliance == Alliance.RED ? red : red.halfTurn();
    }

    private Pose spot(double[] xyDegrees) {
        return spot(xyDegrees[0], xyDegrees[1], xyDegrees[2]);
    }

    /** Drive through these spots and stop at the last one. */
    private Action driveTo(Pose... spots) {
        return follow(new PathFollower(spots));
    }

    private Action follow(PathFollower path) {
        return () -> {
            robot.askIntake(Intake.Ask.OFF);
            if (!robot.now.poseGood) return leaveBlind();
            return robot.driveThrough(path, Settings.Drive.AUTO_SPEED);
        };
    }

    /** Drive slowly to a spot with the intake running. Done early if we get four. */
    private Action pickUpTo(Pose end) {
        return () -> {
            robot.askIntake(Intake.Ask.IN);
            boolean there = robot.driveTo(end, Settings.Auto.PICKUP_SPEED);
            return there || robot.balls.isFull();
        };
    }

    /** Hold still and shoot everything. */
    private boolean shootAll() {
        robot.askIntake(Intake.Ask.OFF);
        if (!robot.now.poseGood && isAtStart()) {
            // No position, but we haven't moved, and the start spot is right where backup shot A works from.
            robot.shootFixed(Settings.Spots.STRAIGHT);
        } else {
            robot.driveTo(shootingFrom(), Settings.Drive.AUTO_SPEED);
            robot.shoot(Shooting.Style.ALWAYS);
        }
        // Keep feeding until nothing has come out for a while. If we trusted the count, one double-counted
        // shot would leave a ball behind, and then we'd pick up a fifth.
        if (!robot.shooting.isDone()) return false;
        robot.stopShooting();
        // We didn't feel all of them go. Maybe one is slow to come up, so feed again while there's time.
        if (shotsThisStep() < ballsBefore && inStep.seconds() < Settings.Auto.KEEP_SHOOTING_SECONDS) return false;
        robot.spin(0);
        return true;
    }

    /** Stay where we were when the step started. Turn only if the turret can't reach. */
    private Pose shootingFrom() {
        if (holdSpot == null) holdSpot = robot.now.pose;
        if (robot.turret.getOutOfReach() != 0) {
            holdSpot = SimpleAim.roomToTurn(new Pose(holdSpot.x, holdSpot.y, robot.now.pose.heading + robot.turret.getOutOfReach()));
        }
        return holdSpot;
    }

    /** As far as we know, we're still where we started. (If the position fails, it stays at the last thing it said.) */
    private boolean isAtStart() {
        return !leftBlind && robot.now.pose.distanceTo(start) < 6;
    }

    /**
     * Without a position we can still get away from the wall, by driving forward for a moment. Only once, and only from
     * the start, or we'd drive into the hive. Then it waits in this step, and goes on if the position comes back.
     */
    private boolean leaveBlind() {
        if (isAtStart()) {
            leftBlind = true;
            blindFor.reset();
        }
        boolean go = leftBlind && blindFor.seconds() < Settings.Auto.BLIND_LEAVE_SECONDS;
        robot.drivePowers(go ? Settings.Auto.BLIND_LEAVE_POWER : 0, 0, 0);
        return false;
    }

    // ------------------------------------------------------------------ running it

    @Override
    public void init() {
        robot = new Robot(hardwareMap, "Auto");
        // The third ball should tip the hive, but if one of them missed, the fourth one tips it. So don't wait to look.
        robot.pauseForTip = false;
        telemetry.setMsTransmissionInterval(100);
        useChoices();
    }

    /** Nothing here moves the robot. (The trigger servo already got told to close, once, in init().) */
    @Override
    public void init_loop() {
        boolean x = gamepad1.xWasPressed();
        boolean b = gamepad1.bWasPressed();
        boolean y = gamepad1.yWasPressed();
        boolean changed = false;
        if (!gamepad1.start) {              // START + A or B is how a gamepad gets connected, so those don't count
            if (x) alliance = Alliance.BLUE;
            if (b) alliance = Alliance.RED;
            if (y) {
                shootFirst = !shootFirst;
                waitSeconds = shootFirst ? 0 : Settings.Auto.WAIT_FOR_PARTNER;
            }
            changed = x || b || y;
        }
        int number = plan.ordinal();
        if (gamepad1.dpadUpWasPressed()) number++;
        if (gamepad1.dpadDownWasPressed()) number--;
        plan = Plan.values()[Math.max(0, Math.min(Plan.values().length - 1, number))];
        if (gamepad1.dpadRightWasPressed()) waitSeconds = Math.min(15, waitSeconds + 1);
        if (gamepad1.dpadLeftWasPressed()) waitSeconds = Math.max(0, waitSeconds - 1);
        if (changed) useChoices();

        telemetry.addData("Alliance", alliance + "   (X = blue, B = red)");
        telemetry.addData("Plan", plan.words + "   (D-pad up/down)");
        telemetry.addData("Wait", waitSeconds + " s   (D-pad left/right)");
        telemetry.addData("We shoot", (shootFirst ? "FIRST, into the end that starts up"
                : "SECOND, from the other side. It does NOT see the tip, it just waits " + waitSeconds + " s") + "   (Y)");
        telemetry.addData("Start spot", start + (robot.now.poseGood ? "  Position ready" : "  Position NOT ready: " + robot.position.getStatus()));
        telemetry.addLine("4 balls loaded, robot touching the wall, turret facing the front?");
        robot.initTask(gamepad1, telemetry);
        if (!Settings.Switches.COMPETITION) telemetry.addLine("PRACTICE. Before an event, set COMPETITION = true in Settings.java and put the code on the robot.");
    }

    private void useChoices() {
        start = spot(shootFirst ? Settings.Auto.START_FIRST : Settings.Auto.START_SECOND);
        robot.startMatch(alliance, start, 4);
        // If our partner makes the first tip, the other end will be up by the time we shoot.
        if (!shootFirst) robot.setHiveUp(robot.hive.getUp().other());
    }

    @Override
    public void start() {
        robot.position.moveTo(start);       // in case somebody nudged it after INIT
        planSteps();
        stepNumber = 0;
        match.reset();
        startStep();
    }

    @Override
    public void loop() {
        robot.look();

        if (match.seconds() > Settings.Auto.STOP_BY) finished = true;
        if (finished) {
            robot.stop();
        } else {
            goParkIfLate();
            runStep();
            if (podCheck.isPodDead(robot.getWantedMotion(), robot.now)) {
                robot.position.forget("A pod didn't count when autonomous drove, or something was in the way. Check both pods.");
                leftBlind = true;           // we're off the wall already, so don't drive forward any more
            }
            getReadyEarly();
            robot.act();
        }
        robot.saveForNextProgram(true);
        telemetryTask();
    }

    @Override
    public void stop() {
        if (robot == null) return;
        robot.stop();
        // Somebody pressed INIT and then STOP. The robot might not be at the start spot at all.
        if (steps.isEmpty()) robot.position.forget("Autonomous never started, so nobody knows where the robot is.");
        robot.saveForNextProgram(true);
    }

    private void runStep() {
        robot.drivePowers(0, 0, 0);         // unless the step says something else
        if (stepNumber >= steps.size()) return;
        Step step = steps.get(stepNumber);
        // The last step (leave or park) can take as long as it needs, like when our partner is in the way. STOP_BY ends it.
        boolean isLast = stepNumber == steps.size() - 1;
        boolean outOfTime = !isLast && inStep.seconds() > step.timeLimit;
        if (outOfTime || step.action.run()) {
            stepNumber++;
            if (step.name.startsWith("Shoot")) afterShooting();
            startStep();
        }
    }

    private void startStep() {
        inStep.reset();
        holdSpot = null;
        ballsBefore = robot.balls.getOnBoard();
        shotsBefore = robot.balls.getShots();
    }

    private int shotsThisStep() {
        return robot.balls.getShots() - shotsBefore;
    }

    private void afterShooting() {
        robot.stopShooting();
        // Three shots tip the hive the first time, so the other end is up now. (With a dead shooter encoder we can't count
        // them, so guess that it worked.)
        boolean mostWentOut = shotsThisStep() >= 3 || robot.shooter.getWheel().isEncoderDead();
        if (mostWentOut && shootFirst && robot.hive.getUp() == HiveSide.atMatchStart(alliance)) {
            robot.setHiveUp(robot.hive.getUp().other());
        }
        String next = steps.get(stepNumber).name;
        if (!next.equals(GARDEN) && !next.equals(FLOOR)) return;
        // Balls on the floor? Only if the intake felt the garden's balls come in, or it couldn't stop at four. And only if
        // the Pinpoint never lost its place, because then the angle can be a little off, and it's a long way.
        boolean floorIsRisky = ballsBefore == 0 || robot.position.getJumps() > 0;
        // If they're stuck inside, picking up four more would be a foul. So skip all that and go park.
        if (!mostWentOut || (next.equals(FLOOR) && floorIsRisky)) stepNumber = steps.size() - 1;
        // We felt three of the four go. The last one could still be inside, so leave room for it, and for one more because
        // the garden's balls touch each other and the intake can't stop between two of them.
        else if (shotsThisStep() == ballsBefore - 1) robot.balls.setOnBoard(2);
    }

    /** Parking is worth 5 for sure. When time is short, skip whatever is left and go. */
    private void goParkIfLate() {
        boolean plansToPark = plan != Plan.LEAVE && plan != Plan.SHOOT_LEAVE;
        if (!plansToPark || headedToPark || match.seconds() < Settings.Auto.PARK_BY) return;
        robot.stopShooting();
        robot.spin(0);
        stepNumber = steps.size() - 1;      // Park is always the last step
        startStep();
        headedToPark = true;
    }

    /** Point the turret and spin up while waiting or driving, so shooting starts right away. */
    private void getReadyEarly() {
        if (stepNumber < steps.size() && steps.get(stepNumber).name.startsWith("Shoot")) return;   // that step does its own aiming
        boolean shootingLater = false;
        for (int i = stepNumber; i < steps.size(); i++) {
            if (steps.get(i).name.startsWith("Shoot")) shootingLater = true;
        }
        if (!robot.now.poseGood) return;
        if (shootingLater && robot.balls.getOnBoard() > 0) robot.aim(robot.plan);
        else robot.spin(0);
    }

    private void telemetryTask() {
        robot.now.mode = stepNumber < steps.size() ? steps.get(stepNumber).name : "Finished";
        robot.now.note = robot.shooting.getNote();
        if (sinceText.seconds() < 0.1) return;
        sinceText.reset();
        telemetry.addData("Step", robot.now.mode);
        telemetry.addData("Time", "%.1f     loop %.0f ms", match.seconds(), robot.now.loopMs);
        telemetry.addData("Position", robot.now.pose + (robot.now.poseGood ? "" : "   LOST. " + robot.position.getStatus()));
        telemetry.addData("Balls", "%d, shot %d", robot.balls.getOnBoard(), robot.balls.getShots());
        telemetry.addData("Shooting", robot.shooting.getNote() + (robot.now.poseGood ? "  (" + robot.plan.reason + ")" : ""));
        robot.showWarnings(telemetry);
    }
}
