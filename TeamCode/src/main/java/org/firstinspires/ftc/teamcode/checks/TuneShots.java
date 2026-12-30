package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.aim.AimSettings;
import org.firstinspires.ftc.teamcode.aim.Hive;
import org.firstinspires.ftc.teamcode.aim.ShotTable;
import org.firstinspires.ftc.teamcode.aim.ShotTuner;
import org.firstinspires.ftc.teamcode.robot.Measured;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.Sticks;
import org.firstinspires.ftc.teamcode.shared.Alliance;
import org.firstinspires.ftc.teamcode.shared.HiveSide;
import org.firstinspires.ftc.teamcode.shared.Pose;

/**
 * Learns how our shooter really throws, from 12 balls. You watch each ball and say what it did.
 * It fixes the smart aim, the distance table and the three backup shots, all at once.
 *
 * Run "2 Shooter Tuner" and "3 Count Shots" first, and "7 Turret Check" if there's a turret motor. Safety glasses on.
 *
 *   1. Push the robot's back flat against the wall, straight out from the raised opening.
 *   2. A shoots one ball. (B stops everything.)
 *   3. Say what it did:   D-pad right = IN    D-pad up = LONG    D-pad down = SHORT
 *                         D-pad left = don't count that one
 *        LONG means it hit the top edge or the back, or went over. SHORT means it hit the front edge
 *        or fell in front. If it missed to the left or right, don't count it.
 *   4. After 6 balls, press Y and drive to our corner on the same wall (the sticks drive slowly between shots). Back
 *      into it until BOTH back corners touch the walls, so the front points out at the hive. Shoot 6 more.
 *      (With a turret motor, keep the back flat on the wall instead and slide into the corner. The turret turns toward
 *      the hive by itself. Left bumper says which side the hive is on.)
 *   5. START saves it. It won't save until both places are done, because one place can't tell a
 *      fast low shot from a slow high one.
 *
 * No field? Y also has "PRACTICE STAND". Face the opening straight on, and set the distance with the triggers.
 * Do 6 balls at about 42 inches and 6 at about 60.
 *
 * The trigger closes as soon as one ball is out. That helps to hold back the next one.
 *
 * Don't worry when it misses on purpose. A shot that's sure to go in teaches it nothing.
 * If shots land to one side, that's not speed. The turret isn't quite facing the front, so turn it a tiny bit by hand.
 * (Only if the turret can turn: X aims 1 degree farther left, right bumper 1 degree right.)
 */
@TeleOp(name = "8 Shot Tuner", group = "2 Tests")
public class TuneShots extends OpMode {
    enum Step { SET_UP, SPIN_UP, SHOOT, ASK }

    /** CORNER needs a turret motor. DIAGONAL is the corner without one, and with our servo: the whole robot points out at 45 degrees. */
    enum Place { WALL, CORNER, DIAGONAL, STAND }

    private static final int BALLS_EACH = 6;
    /** It aims better after every ball, so by the end a few must have gone in. */
    private static final int FEWEST_IN = 3;
    /** Right answers hardly ever ask for more. With LONG and SHORT mixed up it would go to 3900, and then a ball lands 17 feet away. */
    private static final double MOST_RPM = 3400;
    private static final double SURE_ENOUGH = 0.80;

    private Robot robot;
    private ShotTuner tuner;
    private Step step = Step.SET_UP;
    private final ElapsedTime inStep = new ElapsedTime();
    private final ElapsedTime sinceNotReady = new ElapsedTime();
    private Place place = Place.WALL;
    private boolean hiveOnRight = true;     // in the corner
    private double standDistance = 42;      // from the turret to the opening, only for STAND
    private int near;                       // how many balls from the close place, and from the far one
    private int far;
    private double askedRpm;
    private double shotRpm;                 // how fast the wheel was going just before the ball
    private int in;
    private final int[][] saws = new int[2][3];     // {close, far}, and how many went in, long and short from there
    private String result = "";
    private boolean stopped;                // circle was pressed, so the turret holds still too, until the next A

    @Override
    public void init() {
        robot = new Robot(hardwareMap, "Shot Tuner");
        tuner = new ShotTuner();
        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Safety glasses on. Back flat on the wall, straight out from the raised opening.\n"
                + (robot.turret.isMissing() ? "Is the turret facing the front?" : robot.turret.canTurn() ? "THE TURRET MOVES when you press PLAY." : ""));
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
        boolean up = gamepad1.dpadUpWasPressed();
        boolean down = gamepad1.dpadDownWasPressed();
        boolean left = gamepad1.dpadLeftWasPressed();
        boolean right = gamepad1.dpadRightWasPressed();
        boolean y = gamepad1.yWasPressed(), start = gamepad1.startWasPressed();     // always ask, or a press during a shot counts later
        boolean a = gamepad1.aWasPressed() && !gamepad1.start;     // START + A is for connecting a gamepad
        if (gamepad1.xWasPressed() && robot.turret.canTurn()) Measured.set("Turret.TRIM_DEGREES", Settings.Turret.TRIM_DEGREES + 1);
        if (gamepad1.rightBumperWasPressed() && robot.turret.canTurn()) Measured.set("Turret.TRIM_DEGREES", Settings.Turret.TRIM_DEGREES - 1);
        if (Robot.circleWasPressed(this)) {
            stopped = true;
            if (step != Step.ASK) goTo(Step.SET_UP);        // in ASK the ball is out and the wheel is off already, so keep asking
        }

        robot.setFeedSoon(step == Step.SPIN_UP && inStep.seconds() > 3);    // so the trigger is already open when we start feeding
        robot.setFeedAnyway(step == Step.SHOOT);
        if (stopped) robot.turret.holdStill();
        else robot.turret.setTarget(turretAngle() + (robot.turret.canTurn() ? Math.toRadians(Settings.Turret.TRIM_DEGREES) : 0), 0);

        // The sticks drive slowly, but only between shots. So you can go to the next place without stopping the program.
        if (step == Step.SET_UP) robot.drivePowers(0.4 * Sticks.forward(gamepad1), 0.4 * Sticks.left(gamepad1), 0.4 * Sticks.turn(gamepad1));
        else robot.drivePowers(0, 0, 0);

        switch (step) {
            case SET_UP:
                robot.spin(0);
                if (y) nextPlace();
                if (gamepad1.leftBumperWasPressed()) hiveOnRight = !hiveOnRight;
                standDistance += (gamepad1.right_trigger - gamepad1.left_trigger) * 12 * robot.getDt();
                standDistance = Math.max(35, Math.min(90, standDistance));
                if (start) saveIfDone();
                if (a) {
                    double[] spot = spot();
                    double wanted = tuner.nextRpm(spot[0], spot[1]);
                    askedRpm = Math.min(MOST_RPM, wanted);
                    telemetry.speak("Shooting in three seconds. Stand clear.");
                    stopped = false;
                    result = wanted > MOST_RPM ? String.format(java.util.Locale.US, "It wants more than %.0f RPM. Are LONG and SHORT mixed up?", MOST_RPM) : "";
                    goTo(Step.SPIN_UP);
                }
                break;

            case SPIN_UP:
                robot.spin(inStep.seconds() > 3 ? askedRpm : 0);       // time to step back
                if (!robot.now.wheelReady) sinceNotReady.reset();
                boolean turretLate = !robot.turret.isMissing() && !robot.now.turretReady;
                if (turretLate) sinceNotReady.reset();
                if (sinceNotReady.seconds() > 0.5 && robot.shooter.getWheel().isEncoderDead()) {
                    result = "The shooter's encoder isn't moving, so I can't tell how fast the wheel is. Fix its wire first.";
                    goTo(Step.SET_UP);
                } else if (sinceNotReady.seconds() > 0.5) {
                    shotRpm = robot.now.wheelRpm;
                    goTo(Step.SHOOT);
                } else if (inStep.seconds() > 9 && turretLate && robot.turret.isBroken()) {
                    result = "The turret is off, and it doesn't point where it should. Press STOP, turn it to about 45 degrees left, and start again. "
                            + "The screen says what's wrong with it.";
                    goTo(Step.SET_UP);
                } else if (inStep.seconds() > 9) {
                    turretLate &= robot.now.wheelReady;
                    result = (turretLate ? "The turret didn't get there in time." : "The wheel didn't get up to speed in time.")
                            + " Press A to try again. Twice in a row? Then run "
                            + (!turretLate ? "2 Shooter Tuner" : robot.turret.hasWires() ? "Turret Tune" : "7 Turret Check")
                            + ". (After STOP this program starts over with 0 balls.)";
                    goTo(Step.SET_UP);
                }
                break;

            case SHOOT:
                if (robot.didShoot()) goTo(Step.ASK);
                else if (inStep.seconds() > 4) {        // a ball alone can take a few tries
                    result = "I didn't notice a ball leave. Load more, or run 3 Count Shots. If one did leave, answer anyway.";
                    goTo(Step.ASK);
                }
                break;

            case ASK:
                robot.spin(0);          // somebody is about to reach in and load the next ball
                if (right) answer(ShotTuner.Saw.IN);
                else if (up) answer(ShotTuner.Saw.LONG);
                else if (down) answer(ShotTuner.Saw.SHORT);
                else if (left) goTo(Step.SET_UP);
                break;
        }
        robot.act();
        show();
    }

    private void answer(ShotTuner.Saw saw) {
        double[] spot = spot();
        tuner.add(spot[0], spot[1], shotRpm, saw);
        if (spot[0] < 48) near++;
        else far++;
        if (saw == ShotTuner.Saw.IN) in++;
        saws[spot[0] < 48 ? 0 : 1][saw.ordinal()]++;
        result = String.format(java.util.Locale.US, "%d balls, %d in. Sure of %.0f%% from here.",
                tuner.shots(), in, 100 * tuner.sureness(spot[0], spot[1]));
        // Only while we're still at the close place. In the corner, one more Y would switch to the practice stand.
        if (near >= BALLS_EACH && far < BALLS_EACH && spot[0] < 48) {
            result += place == Place.STAND ? "\nEnough from here. Move it back to about 60 inches, and hold the right trigger until it says 60."
                    : "\nEnough from here. Now the farther place (Y).";
        }
        if (near >= BALLS_EACH && far >= BALLS_EACH) result += "\nDone! Press START on the gamepad to save.";
        goTo(Step.SET_UP);
    }

    // ------------------------------------------------------------------ where we're shooting from

    /** With our servo (its cable is short), the whole robot turns in the corner, just like without a turret. TeleOp does the same. */
    private boolean turnsToCorner() {
        return robot.turret.canTurn() && !robot.turret.hasWires();
    }

    private void nextPlace() {
        Place skip = turnsToCorner() ? Place.DIAGONAL : Place.CORNER;
        do place = Place.values()[(place.ordinal() + 1) % Place.values().length];
        while (place == skip);
        result = "";            // or it would still say to press Y
    }

    /**
     * {inches from where the ball leaves to the opening, how far to the side we are in radians}.
     * On the wall and in the corner we know it from the field's size, so nobody has to measure.
     */
    private double[] spot() {
        if (place == Place.STAND) return new double[]{straightOut(standDistance), 0};
        return spotFor(place, hiveOnRight);
    }

    private static double[] spotFor(Place place, boolean hiveOnRight) {
        double[] turret = turretOnField(place, hiveOnRight);
        return ShotTuner.spot(turret[0], turret[1], new Hive(Alliance.RED, HiveSide.AUDIENCE));
    }

    /** How far the turret has to turn, in radians, + left. */
    private double turretAngle() {
        return place == Place.STAND ? 0 : turretAngleFor(place, hiveOnRight);
    }

    private static double turretAngleFor(Place place, boolean hiveOnRight) {
        if (place == Place.DIAGONAL) return 0;
        double[] turret = turretOnField(place, hiveOnRight);
        Hive hive = new Hive(Alliance.RED, HiveSide.AUDIENCE);
        double toHive = Math.atan2(hive.yAt(AimSettings.aimUp) - turret[1], hive.x - turret[0]);
        double angle = toHive - Math.PI / 2;        // the robot faces away from the wall
        return hiveOnRight ? angle : -angle;
    }

    /** The middle of the turret, for the red robot with its back on the audience wall. The other corner is a mirror image. */
    private static double[] turretOnField(Place place, boolean hiveOnRight) {
        if (place == Place.DIAGONAL) {
            // A square robot that's turned 45 degrees can't get as far into the corner as a straight one.
            double halfRobot = Hive.FIELD_HALF + Settings.Position.RESET_X;
            double farther = halfRobot * (Math.sqrt(2) - 1);
            Pose robot = new Pose(Settings.Position.RESET_X + farther, Settings.Position.RESET_Y + farther, Math.PI / 4);
            return new double[]{
                    robot.x + (Settings.Turret.FORWARD_INCHES - Settings.Turret.LEFT_INCHES) * Math.cos(robot.heading),
                    robot.y + (Settings.Turret.FORWARD_INCHES + Settings.Turret.LEFT_INCHES) * Math.sin(robot.heading)};
        }
        double left = hiveOnRight ? Settings.Turret.LEFT_INCHES : -Settings.Turret.LEFT_INCHES;
        double x = place == Place.WALL ? Settings.Field.HIVE_X : Settings.Position.RESET_X;
        return new double[]{x - left, Settings.Position.RESET_Y + Settings.Turret.FORWARD_INCHES};
    }

    /** From inches between the turret and the middle of the opening, to the inches the tuner wants. */
    private static double straightOut(double turretDistance) {
        Hive hive = new Hive(Alliance.RED, HiveSide.REAR);
        return Settings.Field.OPENING_Y + turretDistance - AimSettings.exitForward - hive.yAt(AimSettings.aimUp);
    }

    // ------------------------------------------------------------------ saving

    private void saveIfDone() {
        if (near < BALLS_EACH || far < BALLS_EACH) {
            result = "Not yet. Close: " + near + " of " + BALLS_EACH + ". Far: " + far + " of " + BALLS_EACH + ".";
            return;
        }
        if (in < FEWEST_IN) {
            result = "NOT SAVED. Only " + in + " of " + tuner.shots() + " went in, so something's off. Were LONG and SHORT mixed up? "
                    + "Then press STOP and start over, that's faster. If not, shoot a few more.";
            return;
        }
        if (in == tuner.shots()) {
            result = "NOT SAVED. All " + in + " went in? It misses on purpose, so a few always miss. Say what each ball really did. "
                    + "If they really all went in, shoot a few more. If not, press STOP and start over.";
            return;
        }
        for (int k = 0; k < 2; k++) {
            // All of them SHORT, even though it shot harder every time? Then they probably went long.
            int most = Math.max(saws[k][ShotTuner.Saw.LONG.ordinal()], saws[k][ShotTuner.Saw.SHORT.ordinal()]);
            if (most == saws[k][0] + saws[k][1] + saws[k][2]) {
                result = "NOT SAVED. All " + most + " balls from the " + (k == 0 ? "close" : "far") + " place missed the same way. Were LONG and SHORT mixed up there? "
                        + "Then press STOP and start over, that's faster. If not, shoot a few more there.";
                return;
            }
        }
        double[] wall = spotFor(Place.WALL, true), corner = spotFor(turnsToCorner() ? Place.CORNER : Place.DIAGONAL, true);
        double close = tuner.sureness(wall[0], wall[1]), farther = tuner.sureness(corner[0], corner[1]);
        if (Math.min(close, farther) < SURE_ENOUGH) {
            result = String.format(java.util.Locale.US, "NOT SAVED. Sure of %.0f%% on the wall and %.0f%% in the corner, and it needs %.0f%%. "
                    + "Shoot three more where it's lower, and press START again. Were LONG and SHORT mixed up? Then press STOP and start over.",
                    100 * close, 100 * farther, 100 * SURE_ENOUGH);
            return;
        }
        save();
    }

    /** Everything that depends on how the shooter throws gets worked out again. */
    private void save() {
        double[] learned = tuner.answer();
        if (learned[1] < 0.7 || learned[1] > 1.5) {
            result = "That can't be right. It would mean the ball leaves at " + Math.round(Math.toDegrees(learned[1]))
                    + " degrees. A few answers were probably mixed up, so press STOP and start over. Nothing was saved.";
            return;
        }
        // It learned the real speed, so take off whatever the second driver added while the aim was wrong.
        Measured.put("Shooter.SPEED_TRIM", 0);
        Measured.put("Aim.ballSpeedPerRpm", learned[0]);
        Measured.put("Aim.launchAngle", learned[1]);
        Measured.put("Aim.ballSpeedOffset", 0);         // it learned the whole speed and the whole angle, so nothing from a film gets added
        Measured.put("Aim.launchAnglePerRpm", 0);
        robot.rebuildAim();

        ShotTable table = ShotTable.fromPhysics();
        if (table.rows().size() < 2) {
            result = "These numbers can't reach the hive. Something's wrong. Nothing was saved. Turn the robot off and on, and start over.";
            return;
        }
        for (int i = 0; i < Settings.Shooter.DISTANCE_TABLE.length; i++) {
            double rpm = table.at(straightOut(Settings.Shooter.DISTANCE_TABLE[i][0])).rpm;
            Measured.put("Shooter.DISTANCE_TABLE[" + i + "][1]", Math.rint(rpm));
        }
        saveSpot("STRAIGHT", Place.WALL, true);
        saveSpot("HIVE_ON_LEFT", Place.CORNER, false);
        saveSpot("HIVE_ON_RIGHT", Place.CORNER, true);
        saveSpot("CORNER_NO_TURRET", Place.DIAGONAL, true);
        Measured.save();
        result = String.format(java.util.Locale.US, "SAVED after %d balls. ballSpeedPerRpm = %.4f, launchAngle = %.1f degrees.\n"
                        + "Backup shots: straight %.0f RPM, corner %.0f RPM.", tuner.shots(), AimSettings.ballSpeedPerRpm,
                Math.toDegrees(AimSettings.launchAngle), Settings.Spots.STRAIGHT[0],
                (turnsToCorner() ? Settings.Spots.HIVE_ON_LEFT : Settings.Spots.CORNER_NO_TURRET)[0]);
    }

    /** One of the backup shots: the wheel speed most likely to go in, and the turret angle. */
    private void saveSpot(String name, Place where, boolean onRight) {
        double[] spot = spotFor(where, onRight);
        Measured.put("Spots." + name + "[0]", Math.rint(tuner.bestRpm(spot[0], spot[1])));
        Measured.put("Spots." + name + "[1]", Math.rint(10 * Math.toDegrees(turretAngleFor(where, onRight))) / 10);
    }

    private void goTo(Step next) {
        step = next;
        inStep.reset();
        sinceNotReady.reset();
    }

    private void show() {
        switch (step) {
            case SET_UP:
                telemetry.addLine("LOAD JUST ONE BALL. A = shoot it.   Y = next place.   START = save.   The sticks drive slowly.");
                telemetry.addLine(whereToStand());
                telemetry.addData("Balls", "close %d of %d, far %d of %d", near, BALLS_EACH, far, BALLS_EACH);
                break;
            case ASK:
                telemetry.addLine("WHAT DID IT DO?\nD-pad right = IN\nD-pad up = LONG (hit the top edge or the back, or went over)\n"
                        + "D-pad down = SHORT (hit the front edge, or fell in front)\nD-pad left = don't count it (missed left or right)\n"
                        + "If two came out, say what the FIRST one did, and load one at a time.\nWAIT FOR THE WHEEL TO STOP before you load.");
                break;
            default:
                telemetry.addLine(step + "   B = stop");
        }
        if (stopped) telemetry.addLine(step == Step.ASK ? "Stopped. First say what that ball did, with the D-pad. Then A goes on." : "Stopped. Press A to go on.");
        if (!result.isEmpty()) telemetry.addLine(result);
        telemetry.addData("Wheel", "%.0f of %.0f RPM", robot.now.wheelRpm, robot.now.wheelTargetRpm);
        if (!robot.turret.canTurn()) telemetry.addLine("Do they all miss to the same side? Turn the turret a tiny bit by hand, and press D-pad left for those balls.");
        else telemetry.addData("Turret trim", "%.0f degrees left (X = left, right bumper = right)", Settings.Turret.TRIM_DEGREES);
        robot.showWarnings(telemetry);
    }

    private String whereToStand() {
        switch (place) {
            case WALL:
                return "WALL: back flat on the wall, straight out from the raised opening.";
            case CORNER:
                return "CORNER: back flat on the same wall, side against our side wall. The hive is on the robot's "
                        + (hiveOnRight ? "RIGHT" : "LEFT") + " (left bumper changes it).";
            case DIAGONAL:
                return "CORNER: our corner on the same wall. Back in until BOTH back corners touch the walls, so the front points out at the hive.";
            default:
                return String.format(java.util.Locale.US, "PRACTICE STAND: face the opening. Middle of the turret to the middle "
                        + "of the opening: %.0f inches along the floor (triggers change it).", standDistance);
        }
    }

    @Override
    public void stop() {
        if (robot != null) robot.stop();
    }
}
