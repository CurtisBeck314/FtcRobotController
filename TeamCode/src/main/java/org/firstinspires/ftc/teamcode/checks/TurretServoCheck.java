package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.Measured;
import org.firstinspires.ftc.teamcode.robot.PositionWire;
import org.firstinspires.ftc.teamcode.robot.Robot;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.List;
import java.util.Locale;

/**
 * Finds out if the turret servos work, one alone or both together: how much power moves the turret, which way each one goes, if they spin or go to one
 * spot, how fast they turn, and if they fight each other. It uses the servos' position wires (see PositionWire).
 *
 * Robot sitting still. The turret facing the FRONT and not tied down. Fingers out of the gears.
 * The screen always says what to do next. In short:
 *
 *   During INIT        turn the turret a quarter turn to its LEFT by hand (left when you look from behind the robot), and back
 *                      to the front. Now the program knows which wire it is, and which way is left.
 *   PLAY, then hold A  the power creeps up until the turret moves a little. Then it stands still, and does the same the other way.
 *                      After about 4 seconds it stops by itself and says if the servo SPINS or GOES TO ONE SPOT.
 *   D-pad right        do the same with the second servo, then with BOTH. Is there only one gear on the turret? Then stay with that servo.
 *   X, then hold A     SWEEP: left and right at four speeds. Let go of A and it stops.
 *   X, then hold A     SET UP: one slow turn, and then the turret aims at a few angles, the way TeleOp does (see TurretSetUp). If that
 *                      goes well it saves everything, and from then on TeleOp and Auto aim with the turret.
 *
 *   B is the same as A, but backward.
 *   Hold Y: stand still. D-pad up/down moves the middle, for a servo that creeps while you hold Y.
 *   Bumpers: "that turned the turret to its LEFT / RIGHT". Only needed when the position wire doesn't work. Then every press of A
 *   is a quarter second, a bit harder each time.
 * On a PlayStation gamepad, A is cross, B is circle, X is square and Y is triangle.
 *
 * It keeps the cable safe: from the front, the turret can go 90 degrees to its right and 180 to its left before the cable
 * reaches the chain. The program stops before that (LEFT_END and RIGHT_END).
 *
 * Only the servo you picked gets a signal. The other one is limp, so they can't fight. The position wires go into the ANALOG
 * sockets of a hub. This program reads all of those, so they don't need a name in the configuration.
 *
 * Only SET UP changes settings. Every loop goes into a file on the robot (biobuzz/turret-....csv).
 */
@TeleOp(name = "Turret Servo Check", group = "2 Tests")
public class TurretServoCheck extends OpMode {
    /** Turret degrees. Left is +, and 0 is the front. The cable reaches the chain at about 180 and -90. */
    private static final double LEFT_END = 160;
    private static final double RIGHT_END = -75;
    private static final double SWEEP_TO = 45;
    private static final double SERVO_TURNS = 2;                // the servo gear turns twice for one turn of the turret (60 and 120 teeth)

    private static final double FIRST_POWER = 0.05;
    private static final double MORE_EACH_SECOND = 0.2;
    private static final double MOST_POWER = 0.6;               // an Axon is at full speed from 0.5
    // Without a position wire nothing can stop it before the end of the cable. So only short pushes, a bit harder each time
    private static final double BLIND_SECONDS = 0.25;
    private static final double BLIND_FIRST = 0.15;
    private static final double BLIND_MORE = 0.05;
    private static final double MOST_BLIND = 0.5;
    private static final double NUDGE_SECONDS = 0.5;
    private static final double[] SWEEP_POWERS = {0.15, 0.25, 0.4, 0.6};

    // How far the SERVO turned, in degrees
    private static final double MOVED = 10;
    // At power 0 only a servo that goes to one spot does these
    private static final double WENT_BACK = 5;
    private static final double RAN_AWAY = 15;
    private static final double COAST_SECONDS = 0.15;
    private static final double STILL_SECONDS = 0.7;
    private static final double BY_HAND = 60;

    private static final int BOTH = 2;
    private static final int FIND = 0;
    private static final int NUDGE = 1;
    private static final int SWEEP = 2;
    private static final int SET_UP = 3;
    private static final String[] WHAT = {"TEST IT", "NUDGE", "SWEEP left and right", "SET UP for TeleOp and Auto"};

    private final String[] names = {Settings.Names.TURRET_SPIN_1, Settings.Names.TURRET_SPIN_2, "BOTH"};
    private final CRServo[] servos = new CRServo[2];
    private final double[] middle = new double[2];              // the power where it stands still
    private final int[] leftOnA = new int[2];                   // 1 if A turns the turret left, -1 if right, 0 if we don't know yet
    private final boolean[] awake = new boolean[2];             // it's getting a signal
    private final double[] sent = new double[2];
    private final double[] startPower = {Double.NaN, Double.NaN, Double.NaN};       // what it took to move, for Turret1, Turret2, BOTH
    private final boolean[] tried = new boolean[3];
    private final String[] kind = {"", "", ""};
    private final double[] blind = {BLIND_FIRST, BLIND_FIRST, BLIND_FIRST};         // the next push without a wire
    private final double[] speeds = new double[SWEEP_POWERS.length];                // turret degrees per second
    private final double[] sweepPower = new double[SWEEP_POWERS.length];

    private int picked;
    private int what = FIND;
    private int going;                                          // 1 = the way A goes, -1 = the way B goes, 0 = not moving
    private boolean withA;                                      // A started it, not B
    private double power;
    private boolean mustLetGo;                                  // it stopped by itself, so A and B don't count until they're let go
    private String result = "";
    private final ElapsedTime sincePush = new ElapsedTime();
    private double pushFrom;
    private int findStep;                                       // 0 push, 1 stand still, 2 push the other way, 3 stand still
    private double pushedWay;                                   // which way the wire went, + or -
    private double farthestPush;                                // the farthest it got, so we see if it goes back
    private double afterCoast;
    private int sweepStep;                                      // 0 left, 1 right at the first power, 2 left, 3 right at the second one...
    private double lastSeenMoving;
    private double movingFrom;
    private double timedAt = Double.NaN;                        // when the sweep passed the first of its two marks
    private double timedFrom;
    private int swept = -1;                                     // the speeds are from this one, or from BOTH
    // How late are the servos? The turret turns around a moment after we tell it to
    private double toldAt = Double.NaN;                         // when we told it to turn around
    private double farthestWay, farthestAt;
    private double lateSum;
    private int lateCount;
    private TurretSetUp setUp;                                  // null until somebody starts SET UP

    private boolean holding;                                    // Y is down
    private final ElapsedTime sinceHold = new ElapsedTime();
    private double creepFrom;
    private double creep = Double.NaN;                          // turret degrees per second while it should stand still

    // The position wires. 0 to 3 are on the first hub, 4 to 7 on the second one
    private List<LynxModule> hubs;
    private final PositionWire[] wires = new PositionWire[8];
    private final double[] from = new double[8];                // where each one was when a servo last had power. The rest was by hand
    private final double[] farthest = new double[8];               // the farthest it went from there. Can be + or -
    private int wire = -1;                                      // the one we use. -1 until somebody moved it by hand
    private int second = -1;                                    // another one that moves with it
    private int leftIsUp;                                       // 1 if its number goes up when the turret turns left. 0 if we don't know
    private final ElapsedTime sinceServo = new ElapsedTime();
    private final ElapsedTime sinceLook = new ElapsedTime();
    private final ElapsedTime clock = new ElapsedTime();
    private BufferedWriter file;

    @Override
    public void init() {
        // We don't tell the servos anything here, because that could make them move.
        for (int i = 0; i < 2; i++) servos[i] = hardwareMap.tryGet(CRServo.class, names[i]);
        hubs = hardwareMap.getAll(LynxModule.class);
        for (int i = 0; i < 8; i++) wires[i] = new PositionWire();
        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void init_loop() {
        lookAtWires();
        findWireByHand();
        telemetry.addLine("The turret has to face the FRONT when you press INIT, and not be tied down.");
        telemetry.addLine("NOW: turn it a quarter turn to its LEFT by hand (seen from behind the robot), and back to the front. Then PLAY.");
        for (int i = 0; i < 2; i++) telemetry.addData(names[i], servos[i] == null ? "NOT IN THE CONFIGURATION" : "found");
        showWires();
    }

    @Override
    public void start() {
        Robot.forgetPresses(gamepad1);
        try {
            File folder = Measured.file.getParentFile();
            folder.mkdirs();
            file = new BufferedWriter(new FileWriter(new File(folder, "turret-" + System.currentTimeMillis() / 1000 + ".csv")));
            file.write("seconds,picked,what,power1,power2,turret_degrees,first0,first1,first2,first3,second0,second1,second2,second3\n");
        } catch (IOException e) {
            file = null;        // the test works without it
        }
    }

    @Override
    public void loop() {
        lookAtWires();
        findWireByHand();
        readButtons();

        if (going != 0 && what == SET_UP) setUpTask();
        else if (going != 0) push();
        holdStill(gamepad1.y && going == 0);

        for (int i = 0; i < 2 && !(going != 0 && what == SET_UP); i++) {
            boolean mine = uses(i);
            if (mine && going != 0) run(i, middle[i] + power * going * (picked == BOTH ? wayForBoth(i) : 1));
            else if (mine && holding) run(i, middle[i]);
            else goLimp(i);
        }
        writeLine();
        show();
    }

    private void readButtons() {
        boolean a = gamepad1.a && !gamepad1.start;              // START + A is for connecting a gamepad
        boolean b = gamepad1.b && !gamepad1.start;
        if (!a && !b && !gamepad1.y) mustLetGo = false;
        if (going != 0) {
            if (!(withA ? a : b)) stopPushing("You let go.");
            return;
        }
        if (gamepad1.dpadLeftWasPressed()) pick(Math.max(0, picked - 1));
        if (gamepad1.dpadRightWasPressed()) pick(Math.min(BOTH, picked + 1));
        if (gamepad1.xWasPressed()) {
            what = (what + 1) % WHAT.length;
            result = "";
        }
        if (picked != BOTH) {
            if (gamepad1.leftBumperWasPressed()) itWent(1);
            if (gamepad1.rightBumperWasPressed()) itWent(-1);
            if (gamepad1.dpadUpWasPressed()) moveMiddle(0.01);
            if (gamepad1.dpadDownWasPressed()) moveMiddle(-0.01);
        }
        if ((a || b) && !mustLetGo) startPushing(a ? 1 : -1);
    }

    private void pick(int which) {
        if (which == picked) return;
        picked = which;
        what = FIND;
        result = "";
        creep = Double.NaN;
    }

    // ------------------------------------------------------------------ moving

    private void startPushing(int way) {
        mustLetGo = true;
        String no = isAtTheEnd(way) ? "The end of the cable. Use the other button." : whyNot();
        if (!no.isEmpty()) {
            result = no;
            return;
        }
        going = way;
        withA = way == 1;
        if (what == SET_UP) {
            startSetUp();
            return;
        }
        power = !knowsAngle() ? blind[picked] : what == FIND ? FIRST_POWER : what == NUDGE ? nudgePower() : SWEEP_POWERS[0];
        findStep = 0;
        sincePush.reset();
        pushFrom = servoDegrees();
        movingFrom = pushFrom;
        lastSeenMoving = 0;
        sweepStep = 0;
        timedAt = Double.NaN;
        result = "";
        if (what != SWEEP) return;
        for (int i = 0; i < speeds.length; i++) speeds[i] = 0;
        swept = -1;
        toldAt = Double.NaN;
        lateSum = lateCount = 0;
    }

    private String whyNot() {
        if (picked != BOTH && servos[picked] == null) return names[picked] + " isn't in the configuration.";
        if (picked == BOTH && !(tried[0] && tried[1])) return "First try each servo alone.";
        if (picked == BOTH && (goesToOneSpot(0) || goesToOneSpot(1))) return "Not with a servo that goes to one spot. They could fight.";
        if (what == SWEEP) {
            if (!knowsAngle()) return "SWEEP needs a position wire that works.";
            if (!kind[picked].equals("SPINS")) return "SWEEP is only for a servo that SPINS. First TEST IT (press X (square)).";
        }
        if (what == SET_UP) {
            if (swept != picked) return "First SWEEP with " + names[picked] + ".";
            for (int i = 0; i < 2; i++) {
                if (uses(i) && (!kind[i].equals("SPINS") || leftOnA[i] == 0)) return names[i] + " has to SPIN first. TEST IT alone.";
            }
            if (picked != BOTH && twoGearsMove()) return "Two position wires move, so both gears are on the turret. Take the other gear off, or pick BOTH.";
        }
        return "";
    }

    /** One loop of pushing. Every way it can stop by itself is in here. */
    private void push() {
        double seconds = sincePush.seconds();
        double moved = servoDegrees() - pushFrom;
        if (knowsAngle() && isPastTheEnd()) {
            stopPushing("The end of the cable. Go back with the other button.");
            return;
        }
        if (!knowsAngle()) {
            if (seconds < BLIND_SECONDS) return;
            tried[picked] = true;
            stopPushing(String.format(Locale.US, "That was %.2f power. If the turret moved, press the bumper for the way it went. If not, press again.", power));
            blind[picked] = Math.min(MOST_BLIND, blind[picked] + BLIND_MORE);
        } else if (what == FIND) {
            find(seconds, moved);
        } else if (what == SWEEP) {
            sweep(seconds);
        } else if (seconds > NUDGE_SECONDS) {
            stopPushing(String.format(Locale.US, "The turret turned %.0f degrees at %.2f power.", Math.abs(moved) / SERVO_TURNS, power));
        }
    }

    /** More and more power until it moves. Then power 0: does it stay? Then the same the other way. */
    private void find(double seconds, double moved) {
        if (findStep % 2 == 0) {
            power = FIRST_POWER + MORE_EACH_SECOND * seconds;
            boolean moves = Math.abs(moved) > MOVED;
            if (!moves && power < MOST_POWER) return;
            tried[picked] = true;
            if (!moves) {
                if (findStep == 2) kind[picked] = "ONLY MOVES ONE WAY";
                stopPushing(String.format(Locale.US, "It did NOT move, even at %.2f power.", power));
                return;
            }
            // The other way can take more. Remember the bigger one.
            startPower[picked] = findStep == 0 ? power : Math.max(power, startPower[picked]);
            if (findStep == 0) learnTheWay(moved);
            nextFindStep();
            return;
        }
        power = 0;
        if ((servoDegrees() - farthestPush) * pushedWay > 0) farthestPush = servoDegrees();
        if (seconds < COAST_SECONDS) afterCoast = servoDegrees();
        if (Math.abs(farthestPush - servoDegrees()) > WENT_BACK || Math.abs(servoDegrees() - afterCoast) > RAN_AWAY) {
            kind[picked] = "GOES TO ONE SPOT";
            stopPushing("At power 0 it ran to one spot, so it got switched off.");
        } else if (seconds > STILL_SECONDS) {
            if (findStep == 3) {
                kind[picked] = "SPINS";
                stopPushing("It works.");
            } else {
                going = -going;
                nextFindStep();
            }
        }
    }

    private void nextFindStep() {
        findStep++;
        pushedWay = Math.signum(servoDegrees() - pushFrom);
        pushFrom = servoDegrees();
        farthestPush = pushFrom;
        afterCoast = pushFrom;
        sincePush.reset();
    }

    /** Left and right between SWEEP_TO on both sides, faster each time. */
    private void sweep(double seconds) {
        // Is it still moving? If not, it's stuck, or the wire came out.
        if (Math.abs(servoDegrees() - movingFrom) > MOVED) {
            movingFrom = servoDegrees();
            lastSeenMoving = seconds;
        }
        if (seconds - lastSeenMoving > 1.0) {
            stopPushing("It got STUCK, or the wire came out.");
            return;
        }
        measureLate(seconds);
        int row = sweepStep / 2;
        boolean left = sweepStep % 2 == 0;
        double toward = row >= SWEEP_POWERS.length ? -90 : left ? turretDegrees() : -turretDegrees();
        // Time it over the middle 60 degrees, when it's up to speed.
        if (Double.isNaN(timedAt) && toward > -30) {
            timedAt = seconds;
            timedFrom = toward;
        }
        if (toward > SWEEP_TO) {
            if (timedFrom < 0) speeds[row] = (toward - timedFrom) / (seconds - timedAt);      // the very first one starts in the middle
            timedAt = Double.NaN;
            movingFrom = servoDegrees();
            lastSeenMoving = seconds;
            sweepStep++;
            toldAt = farthestAt = seconds;
            farthestWay = toward;
            row = sweepStep / 2;
            left = !left;
        }
        boolean goHome = row >= SWEEP_POWERS.length;        // the last step: slowly back to the front
        if (goHome && turretDegrees() > -4) {
            swept = picked;
            stopPushing("SWEEP is done.");
            return;
        }
        power = Math.max(SWEEP_POWERS[goHome ? 0 : row], startPower[picked] + 0.03);
        if (!goHome) sweepPower[row] = power;
        if (picked != BOTH) going = leftOnA[picked] * (left ? 1 : -1);
        else going = left ? 1 : -1;
    }

    /** We told it to turn around. How long does it still go the old way? */
    private void measureLate(double seconds) {
        if (Double.isNaN(toldAt)) return;
        double way = sweepStep % 2 == 1 ? turretDegrees() : -turretDegrees();       // the old way is +
        if (way > farthestWay) {
            farthestWay = way;
            farthestAt = seconds;
        } else if (way < farthestWay - 3) {
            lateSum += farthestAt - toldAt;
            lateCount++;
            toldAt = Double.NaN;
        }
    }

    private void startSetUp() {
        double[] front = new double[8];
        for (int w = 0; w < 4 * Math.min(2, hubs.size()); w++) front[socket(w)] = wires[w].getFirstVolts();
        double late = lateCount == 0 ? 0.06 : 1.2 * lateSum / lateCount;
        setUp = new TurretSetUp(hardwareMap, new boolean[]{uses(0), uses(1)}, socket(wire), second < 0 || picked != BOTH ? -1 : socket(second), front, leftIsUp > 0, second >= 0 && farthest[second] > 0,
                new boolean[]{leftOnA[0] < 0, leftOnA[1] < 0}, sweepPower, speeds, startPower[picked], late);
        result = "";
    }

    private void setUpTask() {
        double[] volts = new double[8];
        java.util.Arrays.fill(volts, Double.NaN);
        for (int w = 0; w < 4 * Math.min(2, hubs.size()); w++) volts[socket(w)] = wires[w].getVolts();
        double push = setUp.loop(clock.seconds(), turretDegrees(), volts);
        if (!setUp.getResult().isEmpty()) {
            stopPushing(setUp.getResult());
            return;
        }
        if (Double.isNaN(push)) {               // the real aiming code turns the servos now
            power = setUp.getPower();
            for (int i = 0; i < 2; i++) sent[i] = uses(i) ? power : 0;
            return;
        }
        power = Math.abs(push);
        for (int i = 0; i < 2; i++) if (uses(i)) run(i, push * leftOnA[i]);
    }

    /** This servo is the one we picked, or one of BOTH. */
    private boolean uses(int which) {
        return picked == which || picked == BOTH;
    }

    /** With one gear off, its wire stands still. An empty socket can copy the volts of the one next to it, so that doesn't count. */
    private boolean twoGearsMove() {
        return second >= 0 && Math.abs(wires[second].getFirstVolts() - wires[wire].getFirstVolts()) > 0.2;
    }

    /** The way Settings counts the sockets: 0 to 3 on the Control Hub, 4 to 7 on the Expansion Hub. */
    private int socket(int w) {
        return (hubs.get(w / 4).isParent() ? 0 : 4) + w % 4;
    }

    private void stopPushing(String why) {
        if (what == SET_UP && setUp != null) {
            setUp.stop();
            for (CRServo servo : servos) if (servo != null) servo.setDirection(DcMotorSimple.Direction.FORWARD);       // the way this check has it
        }
        going = 0;
        power = 0;
        mustLetGo = true;
        result = why;
    }

    private double nudgePower() {
        return Double.isNaN(startPower[picked]) ? 0.25 : Math.min(MOST_POWER, startPower[picked] + 0.1);
    }

    /** The position wire tells us if A turns the turret left or right. */
    private void learnTheWay(double moved) {
        if (leftIsUp == 0) return;
        int way = moved * leftIsUp * going > 0 ? 1 : -1;
        if (picked != BOTH) leftOnA[picked] = way;
        else if (leftOnA[0] == 0 && leftOnA[1] == 0) leftOnA[0] = leftOnA[1] = way;
    }

    /** Without a wire, somebody has to look and press a bumper. */
    private void itWent(int way) {
        leftOnA[picked] = withA ? way : -way;
        if (!knowsAngle() && tried[picked]) startPower[picked] = Math.max(BLIND_FIRST, blind[picked] - BLIND_MORE);
        result = "";
    }

    /** With BOTH, A means left. If nobody knows which way they go, they get the same power, because both gears turn the same way. */
    private int wayForBoth(int which) {
        int mine = leftOnA[which];
        int other = leftOnA[1 - which];
        return mine != 0 ? mine : other != 0 ? other : 1;
    }

    /** While somebody holds Y: power 0 (or the middle we moved it to). Does it creep? */
    private void holdStill(boolean hold) {
        if (!hold || mustLetGo || picked == BOTH && !whyNot().isEmpty()) {
            holding = false;
            return;
        }
        if (!holding) {
            holding = true;
            sinceHold.reset();
            pushFrom = servoDegrees();
            creepFrom = Double.NaN;
            creep = Double.NaN;
            result = "";
        }
        if (wire < 0) return;
        double seconds = sinceHold.seconds();
        if (knowsAngle() && isPastTheEnd()) {
            stopPushing("The end of the cable.");
            holding = false;
        } else if (seconds < 0.6) return;
        if (Double.isNaN(creepFrom)) creepFrom = servoDegrees();
        else if (seconds > 1.0) creep = (servoDegrees() - creepFrom) / SERVO_TURNS / (seconds - 0.6);
    }

    private boolean goesToOneSpot(int which) {
        return kind[which].startsWith("GOES");
    }

    private void moveMiddle(double change) {
        middle[picked] = Math.max(-0.15, Math.min(0.15, middle[picked] + change));
        holding = false;        // start measuring the creep again
    }

    private void run(int which, double newPower) {
        if (servos[which] == null) return;
        servos[which].setPower(newPower);
        awake[which] = true;
        sent[which] = newPower;
    }

    /** No signal at all, so it doesn't push. */
    private void goLimp(int which) {
        if (!awake[which]) return;
        awake[which] = false;
        sent[which] = 0;
        if (servos[which] instanceof PwmControl) ((PwmControl) servos[which]).setPwmDisable();
        else servos[which].setPower(0);
    }

    // ------------------------------------------------------------------ the position wires

    /** One message to each hub brings all four of its analog inputs, whether they have a name or not. */
    private void lookAtWires() {
        double seconds = Math.min(0.1, sinceLook.seconds());
        sinceLook.reset();
        for (int h = 0; h < Math.min(2, hubs.size()); h++) {
            LynxModule.BulkData data = hubs.get(h).getBulkData();
            if (data.isFake()) continue;        // the hub didn't answer
            for (int i = 0; i < 4; i++) {
                int w = h * 4 + i;
                wires[w].look(data.getAnalogInputVoltage(i), seconds);
            }
        }
        if (wire >= 0 && wires[wire].getJumps() > 0) {
            wire = -1;                          // loose. Another one might still work
            leftIsUp = 0;
            second = -1;
            if (going != 0) stopPushing("The position wire jumped. It's loose.");
        }
    }

    /** Somebody turned the turret to its left by hand and back. Which wire moved the most, and did it go up or down? */
    private void findWireByHand() {
        if (leftIsUp != 0) return;
        if (going != 0 || holding) sinceServo.reset();
        boolean byHand = sinceServo.seconds() > 0.5;        // it rolls on for a moment after a servo pushed it
        for (int i = 0; i < 8; i++) {
            if (!byHand) {
                from[i] = wires[i].getDegrees();
                farthest[i] = 0;
            }
            double far = wires[i].getDegrees() - from[i];
            if (Math.abs(far) > Math.abs(farthest[i])) farthest[i] = far;
            if (wires[i].getJumps() > 0 || Math.abs(farthest[i]) < BY_HAND) continue;
            if (wire < 0 || Math.abs(farthest[i]) > Math.abs(farthest[wire]) + 5) wire = i;
        }
        // Wait until it's on the way back, so we've seen all of it.
        if (wire < 0 || Math.abs(from[wire] + farthest[wire] - servoDegrees()) < BY_HAND / 2) return;
        leftIsUp = farthest[wire] > 0 ? 1 : -1;
        for (int i = 0; i < 8; i++) {
            if (i != wire && wires[i].getJumps() == 0 && Math.abs(farthest[i]) > 0.8 * Math.abs(farthest[wire])) second = i;
        }
    }

    private boolean knowsAngle() {
        return wire >= 0 && leftIsUp != 0;
    }

    private double servoDegrees() {
        return wire < 0 ? 0 : wires[wire].getDegrees();
    }

    /** Left is +, and the front is 0. */
    private double turretDegrees() {
        return servoDegrees() * leftIsUp / SERVO_TURNS;
    }

    private boolean isAtTheEnd(int way) {
        if (!knowsAngle()) return false;
        int toLeft = way * (picked != BOTH ? leftOnA[picked] : leftOnA[0] != 0 || leftOnA[1] != 0 ? 1 : 0);
        return toLeft > 0 && turretDegrees() > LEFT_END - 5 || toLeft < 0 && turretDegrees() < RIGHT_END + 5;
    }

    /** Past one of the ends, and still going that way. */
    private boolean isPastTheEnd() {
        double turned = (servoDegrees() - pushFrom) * leftIsUp;
        return turretDegrees() > LEFT_END && turned > 2 || turretDegrees() < RIGHT_END && turned < -2;
    }

    private String wireName(int w) {
        return (hubs.get(w / 4).isParent() ? "Control Hub" : "Expansion Hub") + " analog " + w % 4;
    }

    private void writeLine() {
        if (file == null) return;
        try {
            file.write(String.format(Locale.US, "%.3f,%d,%d,%.3f,%.3f,%.1f", clock.seconds(), picked, going == 0 ? holding ? 9 : -1 : what,
                    sent[0], sent[1], turretDegrees()));
            for (PositionWire w : wires) file.write(String.format(Locale.US, ",%.3f", w.getVolts()));
            file.write("\n");
        } catch (IOException e) {
            file = null;
        }
    }

    // ------------------------------------------------------------------ the screen

    private void show() {
        telemetry.addLine("Picked: " + names[picked] + "   (D-pad left/right)        A does: " + WHAT[what] + "   (X (square))");
        telemetry.addLine(going != 0 ? String.format(Locale.US, "MOVING, power %.2f", power) : holding ? "STANDING STILL" : result);
        if (going == 0 && !holding) telemetry.addLine("NEXT: " + next());
        if (holding && !Double.isNaN(creep)) telemetry.addData("Creeping", "%.1f degrees per second. D-pad up/down fixes it", creep);
        for (int i = 0; i < 3; i++) {
            if (i < 2 && servos[i] == null) telemetry.addLine(names[i] + ": NOT IN THE CONFIGURATION");
            else if (tried[i]) telemetry.addLine(names[i] + ": " + describe(i));
        }
        if (speeds[0] > 0) {
            StringBuilder line = new StringBuilder("Speed, degrees per second:");
            for (int i = 0; i < speeds.length; i++) line.append(String.format(Locale.US, "  %.2f: %.0f", sweepPower[i], speeds[i]));
            telemetry.addLine(line.toString());
        }
        showWires();
    }

    private String describe(int i) {
        String words = Double.isNaN(startPower[i]) ? knowsAngle() ? "did NOT move" : "?" : String.format(Locale.US, "moves at %.2f", startPower[i]);
        if (i < 2) words += leftOnA[i] == 0 ? "" : leftOnA[i] > 0 ? ", A goes LEFT" : ", A goes RIGHT";
        if (!kind[i].isEmpty()) words += ", " + kind[i];
        if (i < 2 && middle[i] != 0) words += String.format(Locale.US, ", middle %+.2f", middle[i]);
        if (i == BOTH && !Double.isNaN(startPower[BOTH]) && startPower[BOTH] > 0.1 + Math.min(orBig(startPower[0]), orBig(startPower[1]))) {
            words += ". They FIGHT, one alone is easier";
        }
        return words;
    }

    private static double orBig(double value) {
        return Double.isNaN(value) ? 9 : value;
    }

    private String next() {
        boolean moves = !Double.isNaN(startPower[picked]);
        if (!knowsAngle()) {
            if (!tried[picked] && picked != BOTH) return "turn the turret a quarter turn to its LEFT by hand, and back to the front. If no number below changes, the position wire doesn't work. Then hold A (cross) and watch the turret. It stops after a quarter second.";
            if (picked == BOTH) return "hold A (cross). Does it move better than with one? Send Claude a photo of this screen.";
            return moves ? "hold Y (triangle). If it runs back to one spot, it isn't set up for spinning. Then D-pad right." : "hold A (cross) again, until it moves. At 0.50 and still nothing? D-pad right.";
        }
        if (!tried[picked]) return "hold A (cross) for about 5 seconds, until it stops by itself.";
        if (setUp != null && setUp.isDone()) return "done. The turret should face the exact FRONT now. If it does, press STOP. TeleOp and Auto aim with the turret from now on.";
        if (picked == BOTH ? goesToOneSpot(0) || goesToOneSpot(1) : goesToOneSpot(picked)) return "this servo isn't set up for spinning, so we can't use it. Try the other one (D-pad left/right).";
        if (picked != BOTH && kind[picked].equals("SPINS") && what == FIND) {
            return "ONE gear on the turret? Press X (square) until it says SWEEP. TWO gears? D-pad right, then hold A (cross).";
        }
        if (picked != BOTH && !kind[picked].equals("SPINS")) return "is its gear on? Then try the other servo (D-pad left/right).";
        if (picked == BOTH && !kind[BOTH].equals("SPINS")) return "send Claude a photo of this screen, then press STOP.";
        if (swept == picked) return what == SET_UP ? "hold A (cross) for about 15 seconds. Hands away: it goes 65 degrees to the right and 118 to the left." : "send Claude a photo of this screen. Then press X (square) until it says SET UP.";
        return what == SWEEP ? "hold A (cross) until it says SWEEP is done. Hands away from the turret." : "press X (square) until it says SWEEP.";
    }

    private void showWires() {
        if (wire < 0) {
            telemetry.addLine("No position wire has moved yet.");
        } else if (leftIsUp == 0) {
            telemetry.addLine(String.format(Locale.US, "The turret went %.0f degrees   (%s). Now back to the front.", Math.abs(farthest[wire]) / SERVO_TURNS, wireName(wire)));
        } else {
            telemetry.addLine(String.format(Locale.US, "The turret is %.0f degrees to its %s   (%s%s)", Math.abs(turretDegrees()),
                    turretDegrees() < 0 ? "RIGHT" : "LEFT", wireName(wire), second < 0 ? ", the only one that works" : ", and " + wireName(second) + " says the same"));
        }
        for (int h = 0; h < Math.min(2, hubs.size()); h++) {
            StringBuilder line = new StringBuilder(hubs.get(h).isParent() ? "Control Hub" : "Expansion Hub").append(" analog 0 to 3:");
            for (int i = 0; i < 4; i++) line.append(String.format(Locale.US, "  %.2f", wires[h * 4 + i].getVolts()));
            telemetry.addLine(line.append(" volts").toString());
        }
    }

    @Override
    public void stop() {
        if (setUp != null) setUp.stop();
        for (int i = 0; i < 2; i++) goLimp(i);
        if (file == null) return;
        try {
            file.close();
        } catch (IOException e) {
            // Nothing to do about it. The screen had the answers.
        }
    }
}
