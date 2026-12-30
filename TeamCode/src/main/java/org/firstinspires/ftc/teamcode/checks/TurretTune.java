package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.MatchMemory;
import org.firstinspires.ftc.teamcode.robot.Measured;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.ServoPower;
import org.firstinspires.ftc.teamcode.robot.TurretServos;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Finds out everything about the turret and its one servo (Turret2), and tunes how it aims. Nothing else on the robot moves.
 *
 *   PART 1, BY HAND. Turn the turret from one end to the other and back, twice. Every time it points straight ahead, press cross.
 *   (While it turns, or stop there first. Both work.) If two of them don't agree, it asks again.
 *   At the end point it exactly straight, hold it still, and press cross once more. That last one counts the most.
 *   It keeps the farthest ends it saw, and stays SHORT degrees away from both of them.
 *
 *   PART 2, BY ITSELF. Everybody steps back, somebody says "clear", press triangle. It counts down five seconds. Then it finds
 *     the least power that moves the turret (LEAST),
 *     its speed, how fast it speeds up, how late the servo is and how far it still goes after power 0 (PUSH),
 *     the best numbers for going to an angle (TUNE), and how good that is (CHECK).
 *   About two minutes. Then it goes back to the front, saves everything, and says GOOD or what's wrong.
 *
 * Circle stops it at any time, from both gamepads. Then triangle starts Part 2 again, without doing Part 1 again.
 *
 * What can go wrong, and what it does about it:
 *   The cable reaches the chain     it never goes farther than MOST_RIGHT and MOST_LEFT, and it switches to power 0 so early
 *                                   that the turret stops before our own ends (tooClose)
 *   The position wire falls out     it stops, and Part 1 starts over, because a hand may turn the turret before the plug is back in.
 *                                   It also stops if the hub doesn't answer, or if the turret doesn't move when it should
 *   It turns the wrong way          it stops after a quarter second
 *   A hand is still on it           the countdown starts over
 *   The servo creeps at power 0     it says so and stops
 *
 * A hub only gives its servo sockets power while one of them has a signal. So we give a signal to an empty socket. That keeps the
 * position wire alive while the turret is still loose for your hand (see ServoPower).
 *
 * Every loop goes into a file on the robot (biobuzz/turret-tune-....csv).
 */
@TeleOp(name = "Turret Tune", group = "2 Tests")
public class TurretTune extends OpMode {
    enum Step { HAND, COUNT_DOWN, STILL, LEAST, GO_THERE, PUSH, TUNE, CHECK, DONE, STOPPED }

    // ---- change these if you want it gentler
    /** It stays this many degrees away from both ends. */
    private static final double SHORT = 10;
    /** And never farther than this from the front, even if a hand went too far. The cable reaches the chain at about 90 and 180. */
    private static final double MOST_RIGHT = 75, MOST_LEFT = 165;
    /** If it doesn't move with this much power, something is wrong. */
    private static final double MOST_LEAST = 0.4;
    private static final double SWING_SECONDS = 0.2, SWING_STEP = 0.02;     // how long those small pushes are, and how much stronger each time
    private static final double[] POWERS = {0.10, 0.15, 0.20, 0.25, 0.30, 0.40, 0.50, 0.70};
    private static final double PUSH_SECONDS = 0.35;
    private static final double REST_SECONDS = 0.6;
    private static final int ROUNDS = 2;                        // how many times it does all the pushes
    private static final double COUNT_DOWN_SECONDS = 5;
    private static final double MOST_SECONDS = 270;             // Part 2 never takes longer than this

    // ---- stopping in time. The servo is 0.1 seconds late, and at full speed the turret needs about 50 degrees
    private static final double STOP_SECONDS = 0.15;
    private static final double STOP_ROOM = 10;

    // ---- is it good? In degrees and seconds
    private static final double CLOSE_ENOUGH = 2;
    private static final double MOST_PAST = 5;
    private static final double[] TUNE_MOVES = {60, -60, 20, -20};      // from the front
    private static final double TUNE_SECONDS = 1.4;
    private static final double CHECK_SECONDS = 2.6;          // half a turn takes about 1.7, because it slows down early before an end
    private static final int MOST_TRIES = 8;
    private static final double MOST_PULL = 20;

    private CRServo servo;
    private int which = Settings.Turret.USE_SERVO_1 ? 1 : 2;    // Turret1 or Turret2
    private LynxModule hub;
    private final ElapsedTime clock = new ElapsedTime();
    private Step step = Step.HAND;
    private double now, dt, stepStart, tuneStart;
    private String result = "", note = "";
    private double power;                                       // what the servo gets. + is not always left, see leftSign
    private boolean awake;                                      // the servo has a signal, so it holds the turret

    // ---- the position wire. All four sockets of the Control Hub, because somebody could have used another one
    private final Wire[] wires = {new Wire(), new Wire(), new Wire(), new Wire()};
    private int socket = (int) Math.round(Settings.Turret.WIRE_SOCKET) % 4;
    private double lastAnswer, wireSince = -1;
    private boolean hubWasQuiet;
    private boolean mayTurn;                                    // the turret was turning, or had power, since the hub's last answer
    private double angle, rate;                                 // degrees from the front, left is +. Only right after Part 1

    // ---- Part 1
    private double[] highEnd, lowEnd, front;                    // each one is {turns, volts}
    private int highVisits, lowVisits, lastSide;
    private final List<double[]> passes = new ArrayList<>();    // {turns, volts, which way it was going}. 0 if somebody held it still
    private double[] farthest;                                  // how far it got before it turned around
    private int going;                                          // 1 if the volts climb, -1 if not
    private boolean cameBack;                                   // it turned around since somebody held it still at the front
    private boolean forgotten;                                  // TeleOp leaves the turret alone until this program says GOOD again
    private double[] mostSince, leastSince;                     // how far a hand turned it since it said GOOD
    private double[] tunedFront;                                // the front and the direction that go with the numbers we saved
    private int tunedUp;
    private boolean hadGood;                                    // it said GOOD before, and that's gone now. The turret isn't tied any more!
    private double oldTrim;                                     // how many degrees somebody fixed the aim by hand, with the old front
    private int leftIsUp;                                       // 1 if the volts climb when the turret turns left. 0: we don't know
    private int toldLeft;                                       // the same, but from a person with D-pad left. That one wins

    // ---- Part 2
    private double rightLimit, leftLimit;
    private int leftSign;                                       // 1 if + power turns it left, -1 if right, 0 if we don't know yet
    private double wrongSince = -1, movedFrom, shouldHave, lastPush;
    private double leastLeft, leastRight;
    private int place, half, swings;                            // LEAST: which place, 0 left or 1 right, and how many pushes so far there
    private double firstSwing;                                  // the power of the first push there
    private boolean sawLeft, sawRight, swingOver;               // it moved left, it moved right, and this push did its job
    private double pushFrom;
    private Step after;                                         // what comes after GO_THERE
    private double goal, extra;
    private double arrivedAt = -1;
    private final List<double[]> pushes = new ArrayList<>();    // power, way, speed, late, first move, speeding up, coast, braking, seconds to stop
    private int round, level, way;
    private final double[] times = new double[4000], angles = new double[4000];
    private int samples;
    private double offAt, offAngle, stoppedAt;
    private double topSlope = 700;                              // degrees per second for 1.0 of power, above the least. A guess until PUSH
    private double late = 0.1, braking = 1500, mostPower = 0.4, topSpeed;
    private TurretServos aimer;                                 // the real aiming code, the same one TeleOp uses
    private double startPower, leastPower;
    private double useLate, usePull, useLeast, best;            // the three numbers it tunes, and the best score so far
    private double[] bestOnes = {};
    private int tries, lateUps, checks, move;
    private double lostSince = -1;
    private int gaveUp;
    private double[] targets = {};
    private double moveFrom, past, settled, worstPast, worstOff, worstSeconds, seconds60, score;
    private int shakes, mostShakes;
    private double lastWay;
    private double saidStayBack;
    private BufferedWriter file;

    /** Follows one position wire. 0 to 3.3 volts is one turn of the servo, and then it starts over. So we count the turns. */
    private static final class Wire {
        double volts = Double.NaN, turns, low = 9, high = -9, badFor, least = 9, most = -9, silentFor, zeroFor, beforeZero;
        int jumps;

        void look(double v, double dt, boolean pushing) {
            if (Double.isNaN(volts)) volts = v;
            silentFor = v < 0.006 && pushing ? silentFor + dt : 0;          // standing still it may really be at 0 volts
            double change = v - volts;
            double turned = change - 3.3 * Math.rint(change / 3.3);         // 3.3 volts and 0 volts are the same place
            badFor += dt;
            // Where 3.3 turns into 0 the hub can catch it halfway. No servo turns this fast, so skip it and look again.
            if (Math.abs(turned) * 109 > 10 + 1000 * badFor) {
                if (badFor < 0.1) return;
                jumps++;
            }
            badFor = 0;
            // It said nothing for a while, and now it says something else: the plug was out, and a hand may have turned the turret since.
            // (A good wire says 0 too, right where 3.3 turns into 0. Then it was close to that before, and it still is.)
            boolean reallyZero = beforeZero < 0.15 || beforeZero > 3.15;
            if (zeroFor > 0.15 && Math.abs(turned) > (reallyZero ? 0.2 : 0.03)) jumps++;
            zeroFor = v < 0.006 ? zeroFor + dt : 0;
            if (v >= 0.006) beforeZero = v;
            if (Math.abs(change) > 1.65) turns += change < 0 ? 1 : -1;
            volts = v;
            low = Math.min(low, v);
            high = Math.max(high, v);
            least = Math.min(least, turns * 3.3 + v);
            most = Math.max(most, turns * 3.3 + v);
        }

        double[] mark() {
            return new double[]{turns, volts};
        }

        /** Degrees of the turret, counted from anywhere. Half a turn of the turret is one turn of the servo. */
        double degrees(double[] mark) {
            boolean whole = high - low > 2.5;                               // we've seen all of the volts it has
            double from = whole ? low : 0, to = whole ? high : 3.3;
            return 180 * (mark[0] + (mark[1] - from) / (to - from));
        }

        double travel() {
            return most < least ? 0 : (most - least) / 3.3 * 180;
        }
    }

    // ------------------------------------------------------------------ before PLAY

    @Override
    public void init() {
        Measured.load();
        which = Settings.Turret.USE_SERVO_1 ? 1 : 2;
        for (LynxModule each : hardwareMap.getAll(LynxModule.class)) if (each.isParent()) hub = each;
        findServo();
        telemetry.setMsTransmissionInterval(150);
    }

    private String name() {
        return which == 1 ? Settings.Names.TURRET_SPIN_1 : Settings.Names.TURRET_SPIN_2;
    }

    private void findServo() {
        servo = hardwareMap.tryGet(CRServo.class, name());
        if (servo == null) return;
        servo.setDirection(DcMotorSimple.Direction.FORWARD);
        ServoPower.turnOn(hardwareMap, servo);
        clock.reset();
        now = lastAnswer = 0;
        for (int i = 0; i < 4; i++) wires[i] = new Wire();
    }

    @Override
    public void init_loop() {
        look();
        telemetry.addLine("This runs " + name() + ". That's the servo with the gear on it, right?   (USE_SERVO_1 and USE_SERVO_2 in Settings say which.)");
        if (servo == null || hub == null) {
            telemetry.addLine(name() + " ISN'T IN THE CONFIGURATION, so this can't work.");
            return;
        }
        telemetry.addLine(now < ServoPower.START_SECONDS + 0.1 ? "Waiting for the position wire..." : wires[socket].volts > 0.03 || wires[socket].travel() > 5
                ? String.format(Locale.US, "The position wire works (%.2f volts).", wires[socket].volts)
                : "THE POSITION WIRE SAYS 0. Is it in the Control Hub's ANALOG 0? Turn the turret a bit. If this stays, check the plug.");
        telemetry.addLine("Hands on the turret, nothing in its gears. Press PLAY.");
        telemetry.addLine("If the turret turns by itself now, press STOP and tell Claude.");
    }

    @Override
    public void start() {
        Robot.forgetPresses(gamepad1);
        wires[socket].jumps = 0;
        lastAnswer = now = clock.seconds();
        try {
            File folder = Measured.file.getParentFile();
            folder.mkdirs();
            file = new BufferedWriter(new FileWriter(new File(folder, "turret-tune-" + System.currentTimeMillis() / 1000 + ".csv")));
            file.write("seconds,step,power,signal,volts0,volts1,volts2,volts3,degrees,speed,target,note\n");
        } catch (IOException e) {
            file = null;        // it works without the file
        }
        telemetry.speak("Turn the turret by hand. End to end, twice.");
    }

    // ------------------------------------------------------------------ every loop

    @Override
    public void loop() {
        look();
        if (servo == null || hub == null) {
            telemetry.addLine("There's no " + name() + ".");
            return;
        }
        if (Robot.circleWasPressed(this) && isRunning()) halt("You pressed circle.");
        if (isRunning()) watch();
        switch (step) {
            case HAND:
            case DONE:
            case STOPPED:
                byHand();
                break;
            case COUNT_DOWN:
                countDown();
                break;
            case STILL:
                still();
                break;
            case LEAST:
                least();
                break;
            case GO_THERE:
                goThere();
                break;
            case PUSH:
                push();
                break;
            case TUNE:
            case CHECK:
                aim();
                break;
        }
        writeLine();
        show();
    }

    private boolean isRunning() {
        return step != Step.HAND && step != Step.DONE && step != Step.STOPPED;
    }

    private void goTo(Step next) {
        step = next;
        stepStart = now;
        movedFrom = angle;
        shouldHave = 0;
        wrongSince = -1;
        if (!isRunning()) Robot.forgetPresses(gamepad1);        // or a triangle from a minute ago would start it again right after circle
        try {
            if (file != null) file.flush();
        } catch (IOException e) {
            file = null;
        }
    }

    private double sinceStep() {
        return now - stepStart;
    }

    /** Reads the hub once, and works out where the turret is. */
    private void look() {
        double before = now;
        now = clock.seconds();
        dt = Math.max(0.0005, Math.min(0.1, now - before));
        if (hub == null) return;
        mayTurn |= leftPower() != 0 || Math.abs(rate) > 20;
        LynxModule.BulkData data = hub.getBulkData();
        if (data.isFake()) {                                    // the hub didn't answer
            hubWasQuiet = true;
            return;
        }
        if (now - lastAnswer > 0.08) hubWasQuiet = true;
        // It turned on, or a hand turned it, and we don't know how far. This also has to work right after a stop.
        boolean lostTrack = now - lastAnswer > (mayTurn ? 0.18 : 0.25) && (mayTurn || !isRunning());
        mayTurn = false;
        lastAnswer = now;
        if (servo == null || now < ServoPower.START_SECONDS) return;      // the wire says 0 until the sockets have had power for a moment
        for (int i = 0; i < 4; i++) wires[i].look(data.getAnalogInputVoltage(i), dt, leftPower() != 0);
        if (lostTrack) wire().jumps++;
        if (!isRunning() && wires[socket].travel() < 5) {
            for (int i = 0; i < 4; i++) if (wires[i].travel() > 60 && wires[i].jumps == 0) socket = i;
        }
        double degrees = front == null ? 0 : (wire().degrees(wire().mark()) - wire().degrees(front)) * (leftIsUp == 0 ? 1 : leftIsUp);
        if (front == null) degrees = wire().degrees(wire().mark());
        double seen = (degrees - angle) / dt;
        if (Math.abs(seen) < 1500) rate += dt / (dt + 0.02) * (seen - rate);
        angle = degrees;
    }

    private Wire wire() {
        return wires[socket];
    }

    /** + turns it left. Before we know which way that is, + is just +. */
    private void drive(double newPower) {
        double wanted = newPower * (leftSign == 0 ? 1 : leftSign);
        // The hub was quiet for a moment, so it may have missed the last one. The SDK skips the same power again, so say something else first.
        if (hubWasQuiet) servo.setPower(wanted + 0.002);
        hubWasQuiet = false;
        servo.setPower(wanted);
        power = wanted;
        awake = true;
    }

    private void letGo() {
        if (awake && servo instanceof PwmControl) ((PwmControl) servo).setPwmDisable();
        power = 0;
        awake = false;
    }

    /** The power it gets now, + is left. */
    private double leftPower() {
        return (aimer != null && isRunning() ? aimer.getPower() : power * (leftSign == 0 ? 1 : leftSign));
    }

    // ------------------------------------------------------------------ staying safe

    private double room(double direction) {
        return direction > 0 ? leftLimit - angle : angle - rightLimit;
    }

    /** It couldn't stop before our own end if we wait any longer. */
    private boolean tooClose(double direction) {
        return room(direction) < Math.max(0, rate * direction) * STOP_SECONDS + (Math.abs(rate) > 15 ? STOP_ROOM : 2);
    }

    /** Everything that has to end it right away. */
    private void watch() {
        String no = "";
        if (now - lastAnswer > 0.15) no = "The Control Hub didn't answer for a moment.";
        else if (wire().jumps > 0) no = "The position wire jumped or came loose. Check its plug.";
        else if (wire().silentFor > 0.25) {
            no = "The position wire says nothing. Check its plug.";
            wire().jumps++;                                     // a hand may turn it before the plug is back in, so count from the start again
        }
        else if (step == Step.COUNT_DOWN) return;
        else if (angle > leftLimit + 4 && rate > 10 || angle < rightLimit - 4 && rate < -10) no = "It came too close to the end of the cable.";
        else if (now - tuneStart > MOST_SECONDS) no = "It took too long.";
        double push = leftPower();
        // Is it going the other way? It may still be rolling from before, but not for long.
        boolean wrongWay = leftSign != 0 && push * rate < 0 && Math.abs(rate) > 25;
        if (!wrongWay || push * lastPush <= 0) wrongSince = -1;      // it takes a moment to turn around
        else if (wrongSince < 0) wrongSince = now;
        else if (now - wrongSince > 0.3) no = "It turned the WRONG way.";
        lastPush = push;
        // Does it go where we push it? If not, it's jammed, or the wire sticks, and then we don't know where the turret is.
        if (Math.abs(angle - movedFrom) > 2 || push == 0) {
            movedFrom = angle;
            shouldHave = 0;
        } else if (step == Step.GO_THERE || step == Step.PUSH) {
            shouldHave += Math.max(0, Math.abs(push) - startPowerSoFar()) * topSlope * dt;
            if (shouldHave > 14 + 0.12 * topSlope * Math.max(0, Math.abs(push) - startPowerSoFar())) no = "It got a push and didn't turn. Is it jammed, or did the wire come loose?";
        }
        if (!no.isEmpty()) halt(no);
    }

    private double startPowerSoFar() {
        return Math.max(leastLeft, leastRight);
    }

    /** It moved while it should stand still. So power 0 doesn't hold it, and it's better without a signal. */
    private void cut(String why) {
        halt(why);
        letGo();
    }

    private void halt(String why) {
        if (aimer != null) aimer.setPower(0);
        aimer = null;
        servo.setDirection(DcMotorSimple.Direction.FORWARD);
        hubWasQuiet = true;                                     // so it really says it again
        leftSign = 0;
        drive(0);
        result = "STOPPED. " + why;
        note = result;
        telemetry.speak("Stopped. " + why);
        goTo(Step.STOPPED);
    }

    // ------------------------------------------------------------------ Part 1: by hand

    private void byHand() {
        // Hold it for a second after it moved by itself. Then let go, so a hand can turn it again.
        if (awake) {
            if (step != Step.DONE && now > lastAnswer) stepStart = now;             // a quiet hub doesn't hear this 0, so the time starts when it's back
            hubWasQuiet |= sinceStep() < 0.3;
            drive(0);
            if (step != Step.DONE && sinceStep() > 1.5) letGo();
        }
        Wire w = wire();
        if (w.jumps > 0 && now - lastAnswer < 0.05) {
            if (wireSince < 0) wireSince = now;
            if (now - wireSince > 0.5) {
                String before = step == Step.STOPPED ? result : "The position wire jumped.";
                startOver();
                step = Step.HAND;
                result = before + " Then start over: end to end, twice.";
            }
            return;
        }
        if (Double.isNaN(w.volts)) return;                      // it hasn't said anything yet
        double raw = w.degrees(w.mark());
        if (step == Step.HAND) {
            if (highEnd == null || raw > w.degrees(highEnd)) highEnd = w.mark();
            if (lowEnd == null || raw < w.degrees(lowEnd)) lowEnd = w.mark();
        }
        boolean cross = gamepad1.aWasPressed() && !gamepad1.start;
        if (!forgotten || !Settings.Turret.SERVOS_CHECKED) {
            mostSince = leastSince = null;
        } else {
            // It said GOOD, and now somebody turns it end to end and presses cross again. So the gear may be on differently: that's a new Part 1.
            if (mostSince == null || raw > w.degrees(mostSince)) mostSince = w.mark();
            if (leastSince == null || raw < w.degrees(leastSince)) leastSince = w.mark();
            if (cross && w.degrees(mostSince) - w.degrees(leastSince) > 180) {
                hadGood = true;
                Measured.put("Turret.SERVOS_CHECKED", 0);
                Measured.save();
                startOver();
                step = Step.HAND;
                result = "";
                return;
            }
        }
        if (farthest == null) farthest = w.mark();
        double since = raw - w.degrees(farthest);
        if (Math.abs(since) > 20 && since * going <= 0) {
            going = since > 0 ? 1 : -1;
            cameBack = true;
        }
        if (since * going > 0) farthest = w.mark();
        double high = w.degrees(highEnd), low = w.degrees(lowEnd);
        if (high - low > 100) {
            if (!forgotten) {                                   // the old numbers don't count any more. The gear may be on differently now
                forgotten = true;
                hadGood = Settings.Turret.SERVOS_CHECKED;
                Measured.put("Turret.SERVOS_CHECKED", 0);
                Measured.save();
            }
            if (raw > high - 25 && lastSide != 1) {
                lastSide = 1;
                highVisits++;
            } else if (raw < low + 25 && lastSide != -1) {
                lastSide = -1;
                lowVisits++;
            }
            if (step == Step.HAND && highVisits >= 2 && lowVisits >= 2) result = "";       // "Start over", and they did
        }
        if (cross) {
            boolean still = Math.abs(rate) < 8;
            if (still) {
                if (front != null && cameBack) passes.add(new double[]{front[0], front[1], 0});     // the newest one is the front, but they should agree
                cameBack = false;
                front = w.mark();
                note = "STRAIGHT, held still";
            } else {
                // Up or down on the wire, because rate changes its sign once we know which way is left.
                passes.add(new double[]{w.turns, w.volts, Math.signum(rate) * (leftIsUp == 0 ? 1 : leftIsUp)});
                note = "straight while moving";
            }
            gamepad1.rumble(100);
        }
        // The cable lets it turn a lot farther to its left than to its right.
        if (front != null) {
            double up = high - w.degrees(front), down = w.degrees(front) - low;
            // It has to be a lot. A hand that stops early on the left side would look like left and right swapped.
            leftIsUp = up > 120 && up > down + 40 ? 1 : down > 120 && down > up + 40 ? -1 : 0;
            if (gamepad1.dpadLeftWasPressed() && Math.abs(raw - w.degrees(front)) > 10) toldLeft = raw > w.degrees(front) ? 1 : -1;
            if (toldLeft != 0) leftIsUp = toldLeft;
        }
        if (gamepad1.yWasPressed()) {
            String missing = whatIsMissing();
            if (missing.isEmpty()) startCountDown();
            else telemetry.speak(missing);         // the screen says it after NEXT
        }
    }

    private void startOver() {
        for (int i = 0; i < 4; i++) wires[i] = new Wire();
        highEnd = lowEnd = front = farthest = null;
        highVisits = lowVisits = lastSide = leftIsUp = toldLeft = going = 0;
        passes.clear();
        tunedFront = null;
        wireSince = -1;
    }

    /** Blank when Part 2 can start. */
    private String whatIsMissing() {
        if (wire().zeroFor > 0.5) return "The position wire says nothing. Check its plug.";
        if (highVisits < 2 || lowVisits < 2) return "Turn it from one end to the other and back, twice.";
        if (front == null) return "Point it exactly straight, hold it still, and press cross.";
        if (Double.isNaN(passesSay())) return "Turn it past straight both ways, and press cross each time it points straight.";
        if (Math.abs(passesSay()) > 15) return "You pressed cross at two different places. Point it exactly straight, hold it still, and press cross. If this stays, press STOP and start again.";
        if (leftIsUp == 0) return "Turn it a bit to its left, hold it there, and press D-pad left.";
        double a = (wire().degrees(highEnd) - wire().degrees(front)) * leftIsUp, b = (wire().degrees(lowEnd) - wire().degrees(front)) * leftIsUp;
        if (Math.min(a, b) > -45) return "It hasn't been to its right end yet. Turn it all the way right, then back to straight. If this stays, press STOP and start again.";
        // Somebody who stands in front of it turns it to the wrong side for D-pad left. This finds that too.
        if (Math.min(a, b) >= -115 && Math.max(a, b) < 120) return "It hasn't been to its left end yet. Turn it all the way left, then back to straight. If this stays, press STOP and start again.";
        if (Math.max(a, b) > 210 || Math.min(a, b) < -115)
            return "That can't be right: the cable lets it turn about 180 to its left and 90 to its right. Press STOP, start again, and press cross only when it's straight.";
        if (Math.abs(angle) > 35) return "Point it to the front first.";
        if (Math.abs(rate) > 10) return "Hands off first.";
        return "";
    }

    /** How far the front is from where cross said it was before. NaN if nobody pressed it often enough to tell. */
    private double passesSay() {
        if (front == null) return Double.NaN;
        double[] sum = new double[3], count = new double[3];
        double held = Double.NaN;
        for (double[] p : passes) {
            sum[(int) p[2] + 1] += wire().degrees(p);
            count[(int) p[2] + 1]++;
            double away = wire().degrees(p) - wire().degrees(front);
            if (p[2] == 0 && !(Math.abs(away) >= Math.abs(held))) held = away;      // held still twice at the same place is as good
        }
        // While it turns, a thumb is late. So take the middle of both ways.
        double turning = (sum[0] / count[0] + sum[2] / count[2]) / 2 - wire().degrees(front);
        return (count[0] > 0 && count[2] > 0 ? turning : held) * (leftIsUp == 0 ? 1 : leftIsUp);
    }

    /** How far the turret is from the front when its wire starts over at 0 volts. The closest one, because it comes every half turn. */
    private double jumpFromFront() {
        return front == null ? 99 : Math.IEEEremainder(wire().degrees(front), 180);
    }

    // ------------------------------------------------------------------ Part 2: by itself

    private void startCountDown() {
        double a = (wire().degrees(highEnd) - wire().degrees(front)) * leftIsUp, b = (wire().degrees(lowEnd) - wire().degrees(front)) * leftIsUp;
        leftLimit = Math.min(MOST_LEFT, Math.max(a, b) - SHORT);
        rightLimit = Math.max(-MOST_RIGHT, Math.min(a, b) + SHORT);
        aimer = null;
        leftSign = 0;
        drive(0);                                               // from here on the servo holds it
        result = "";
        note = String.format(Locale.US, "ends %.1f right and %.1f left", -Math.min(a, b), Math.max(a, b));
        tuneStart = now;
        pushFrom = angle;
        telemetry.speak("Hands off and stand back. The turret turns by itself in five seconds.");
        goTo(Step.COUNT_DOWN);
    }

    private void countDown() {
        drive(0);
        if (Math.abs(angle - pushFrom) > 5) {
            cut("Somebody is still turning it. Hands off, point it to the front, then press triangle again.");
            return;
        }
        if (sinceStep() < COUNT_DOWN_SECONDS) return;
        pushFrom = angle;
        saidStayBack = now;
        goTo(Step.STILL);
    }

    /** Does it stand still at power 0? */
    private void still() {
        drive(0);
        if (Math.abs(angle - pushFrom) > 3) {
            cut("It turns by itself at power 0. Did somebody touch it? If not, tell Claude.");
            return;
        }
        if (sinceStep() < 1) return;
        note = String.format(Locale.US, "creeps %.2f degrees in a second", angle - pushFrom);
        leastLeft = leastRight = 0;
        place = half = swings = 0;
        firstSwing = 0.03;
        sawLeft = sawRight = swingOver = false;
        pushes.clear();
        goTo(Step.LEAST);
        pushFrom = angle;
    }

    /**
     * Short pushes left and right in turns, each pair a bit stronger, until it moved 2 degrees both ways. In three places.
     * In turns, because if the position wire sticks we can't see it move. Then it only swings around where it was, and never walks away.
     */
    private void least() {
        double direction = half == 0 ? 1 : -1, moved = angle - pushFrom;
        double push = firstSwing + SWING_STEP * (swings / 2);
        double pushFor = Math.min(SWING_SECONDS, 15 / (700 * Math.max(0.01, push - 0.03)));      // never more than about 15 degrees
        if (sinceStep() < pushFor) {
            if (Math.abs(moved) > 2 || leftSign != 0 && tooClose(direction)) swingOver = true;
            drive(swingOver ? 0 : push * direction);
            return;
        }
        drive(0);
        if (sinceStep() < pushFor + 0.4) return;
        // The very first one that moves tells us which way + goes. There's room both ways, because it starts at the front.
        if (leftSign == 0 && Math.abs(moved) > 2) {
            leftSign = moved * direction > 0 ? 1 : -1;
            note = leftSign > 0 ? "+ power turns it LEFT" : "+ power turns it RIGHT";
            direction = Math.signum(moved);
        }
        if (moved * direction > 2) {
            if (direction > 0 && !sawLeft) leastLeft = Math.max(leastLeft, push);
            if (direction < 0 && !sawRight) leastRight = Math.max(leastRight, push);
            sawLeft |= direction > 0;
            sawRight |= direction < 0;
            note = String.format(Locale.US, "%s moves %s with %.3f", note, direction > 0 ? "left" : "right", push);
        }
        half = direction > 0 ? 1 : 0;                           // now the other way
        swings++;
        swingOver = false;
        pushFrom = angle;
        if (sawLeft && sawRight) {
            double[] places = {0, Math.min(70, leftLimit - 40), Math.max(-45, rightLimit + 30)};
            half = swings = 0;
            sawLeft = sawRight = false;
            firstSwing = Math.max(0.03, Math.min(leastLeft, leastRight) - 0.03);
            if (++place == places.length) nextPush();
            else goThere(places[place], Step.LEAST);
            return;
        }
        // After the first place we know about how much it takes. So never a lot more than that.
        if (firstSwing + SWING_STEP * (swings / 2) > (place > 0 ? Math.min(MOST_LEAST, 2 * startPowerSoFar() + 0.05) : MOST_LEAST)) {
            halt("It didn't move, even with " + String.format(Locale.US, "%.2f", push) + " power. Is it jammed, is a gear off, or does the position wire stick?");
            return;
        }
        goTo(Step.LEAST);
    }

    /** Get to an angle with simple slow power, only to have room for what comes next. */
    private void goThere(double where, Step next) {
        goal = Math.max(rightLimit + 6, Math.min(leftLimit - 6, where));
        after = next;
        extra = 0;
        arrivedAt = -1;
        goTo(Step.GO_THERE);
    }

    private void goThere() {
        double off = goal - angle, direction = Math.signum(off);
        if (arrivedAt < 0 && (Math.abs(off) < Math.max(2.5, Math.abs(rate) * 0.12) || tooClose(direction))) arrivedAt = now;
        if (arrivedAt >= 0) {
            drive(0);
            if (now - arrivedAt < 0.45) return;
            pushFrom = angle;
            goTo(after);
            return;
        }
        if (sinceStep() > 12) {
            halt("It didn't get where it should.");
            return;
        }
        double speed = Math.max(25, Math.min(Math.abs(off) > 60 ? 110 : 40, room(direction) / 0.8));        // slower close to an end, in case the hub or the wire quits
        if (Math.abs(rate) < speed / 3 && sinceStep() > 0.3) extra += 0.12 * dt;        // it needs a bit more
        drive(direction * Math.min(0.5, Math.max(leastLeft, leastRight) + speed / topSlope + extra));
    }

    // ---- how fast, how late, how far

    /** Picks the next push. Every power goes left and right, ROUNDS times. */
    private void nextPush() {
        if (pushes.isEmpty()) {
            round = level = 0;
            way = 1;
        }
        while (true) {
            if (level == POWERS.length) {
                level = 0;
                round++;
            }
            if (round == ROUNDS) {
                workItOut();
                return;
            }
            double p = POWERS[level], base = Math.max(leastLeft, leastRight);
            boolean pointless = p < Math.min(leastLeft, leastRight) - 0.02 || p == 0.70 && speedAt(0.50) < 1.05 * speedAt(0.40);
            double speed = Math.min(420, 1.15 * topSlope * Math.max(0.03, p - 0.5 * base)), need = speed * (PUSH_SECONDS + STOP_SECONDS) + STOP_ROOM + 4;
            if (pointless || need > leftLimit - rightLimit - 14) {
                way = 1;
                level++;
                continue;
            }
            // The fast ones start at the far end. If the hub went quiet in the middle, the turret would just turn on.
            boolean far = speed > 120 && room(way) < leftLimit - rightLimit - 25;
            if (room(way) < need || far) {
                goThere(way > 0 ? rightLimit : leftLimit, Step.PUSH);
            } else {
                goTo(Step.PUSH);
            }
            samples = 0;
            offAt = -1;
            pushFrom = angle;
            return;
        }
    }

    private void push() {
        double t = sinceStep();
        if (offAt < 0) {
            boolean early = t > 0.05 && tooClose(way);
            if (t > PUSH_SECONDS || early) {
                offAt = t;
                offAngle = angle;
                stoppedAt = t;
                if (early) note = "stopped early, for the cable";
                drive(0);
            } else {
                drive(way * POWERS[level]);
            }
        } else {
            drive(0);
            if (Math.abs(rate) > 8) stoppedAt = t;
        }
        if (samples < times.length) {
            times[samples] = t;
            angles[samples++] = angle * way;
        }
        if (offAt < 0 || t < offAt + REST_SECONDS) return;
        studyPush();
        if (way == 1) way = -1;
        else {
            way = 1;
            level++;
        }
        nextPush();
    }

    /** What did that push show? */
    private void studyPush() {
        double from = pushFrom * way, end = angles[samples - 1];
        // The straight part: from 0.15 seconds on, until a moment after power 0. Before that it's still speeding up.
        double n = 0, st = 0, sa = 0, stt = 0, sta = 0, firstMove = -1;
        for (int i = 0; i < samples; i++) {
            if (firstMove < 0 && angles[i] - from > 1.2) firstMove = times[i];
            if (times[i] < 0.15 || times[i] > offAt + 0.05) continue;
            n++;
            st += times[i];
            sa += angles[i];
            stt += times[i] * times[i];
            sta += times[i] * angles[i];
        }
        double below = n * stt - st * st;
        if (n < 4 || below <= 0) return;
        double speed = (n * sta - st * sa) / below, start = (sa - speed * st) / n;
        double lateHere = speed > 20 ? (from - start) / speed : Double.NaN;        // that line crosses the start angle here
        double speedUp = firstMove > 0 && lateHere > firstMove - 1.2 / Math.max(20, speed) ? speed / (2 * Math.max(0.004, lateHere - firstMove + 1.2 / speed)) : Double.NaN;
        double coast = end - offAngle * way;
        double dead = 0.085;                                                       // for this long it doesn't notice the power is 0
        double brake = speed > 60 && coast > dead * speed ? speed * speed / (2 * (coast - dead * speed)) : speed > 60 ? 5000 : Double.NaN;
        brake = Math.min(5000, brake);
        pushes.add(new double[]{POWERS[level], way, speed, lateHere, firstMove, speedUp, coast, brake, stoppedAt - offAt});
        note = String.format(Locale.US, "push %.2f %s: %.0f degrees per second; late %.3f; first move %.3f; speeds up %.0f; coasts %.1f degrees in %.2f s; brakes %.0f",
                POWERS[level], way > 0 ? "left" : "right", speed, lateHere, firstMove, speedUp, coast, stoppedAt - offAt, brake);
        double above = POWERS[level] - Math.max(leastLeft, leastRight);
        if (above > 0.04 && speed > 30) topSlope = Math.max(300, Math.min(1500, pushes.size() < 4 ? speed / above : Math.max(topSlope * 0.9, speed / above)));
    }

    private double speedAt(double p) {
        double sum = 0;
        int count = 0;
        for (double[] each : pushes) {
            if (each[0] != p) continue;
            sum += each[2];
            count++;
        }
        return count == 0 ? 0 : sum / count;
    }

    private double middleOf(int what, double slowest) {
        List<Double> list = new ArrayList<>();
        for (double[] each : pushes) if (each[2] > slowest && !Double.isNaN(each[what])) list.add(each[what]);
        if (list.isEmpty()) return Double.NaN;
        java.util.Collections.sort(list);
        return list.get(list.size() / 2);
    }

    /** All the pushes together give the numbers the aiming code needs. */
    private void workItOut() {
        topSpeed = 0;
        for (double p : POWERS) topSpeed = Math.max(topSpeed, speedAt(p));
        if (topSpeed < 40) {
            halt("It hardly moved. The fastest was " + Math.round(topSpeed) + " degrees per second.");
            return;
        }
        // Speed goes up in a straight line with power, until the servo is at its fastest. Find that line, without the fastest ones.
        double n = 0, sp = 0, sv = 0, spp = 0, spv = 0;
        for (double[] each : pushes) {
            if (speedAt(each[0]) > 0.9 * topSpeed || each[2] < 12) continue;
            n++;
            sp += each[0];
            sv += each[2];
            spp += each[0] * each[0];
            spv += each[0] * each[2];
        }
        double below = n * spp - sp * sp, slope = (n * spv - sp * sv) / below, zero = (sp - sv / slope) / n;
        startPower = Math.max(leastLeft, leastRight);
        if (!(below > 1e-9) || !(slope > 100)) {                // too few of them
            zero = Math.min(leastLeft, leastRight) * 0.7;
            slope = topSpeed / (0.5 - zero);
        }
        leastPower = Math.max(0.02, Math.min(startPower, zero));
        mostPower = Math.max(0.2, Math.min(0.7, 1.05 * (leastPower + topSpeed / slope)));     // more power than this doesn't help
        double lateNow = middleOf(3, 60), brakeNow = middleOf(7, 100);
        if (!Double.isNaN(lateNow)) late = lateNow;
        if (!Double.isNaN(brakeNow)) braking = Math.max(500, brakeNow);

        Wire w = wire();
        tunedFront = front;
        tunedUp = leftIsUp;
        hadGood |= Settings.Turret.SERVOS_CHECKED;
        Measured.put("Turret.SERVOS_CHECKED", 0);               // TeleOp leaves the turret alone until this says it's good
        Measured.put("Turret.USE_SERVO_1", which == 1 ? 1 : 0);
        Measured.put("Turret.USE_SERVO_2", which == 2 ? 1 : 0);
        Measured.put("Names.TURRET_SPIN_" + which + "_REVERSED", leftSign < 0 ? 1 : 0);
        Measured.put("Turret.WIRE_SOCKET", socket);
        Measured.put("Turret.BACKUP_SOCKET", -1);
        Measured.put("Turret.WIRE_LOW", w.low);
        Measured.put("Turret.WIRE_HIGH", w.high);
        Measured.put("Turret.WIRE_FRONT", front[1]);
        if (Settings.Turret.TRIM_DEGREES != 0) oldTrim = Settings.Turret.TRIM_DEGREES;
        Measured.put("Turret.TRIM_DEGREES", 0);                 // that one was for the old front
        Measured.put("Turret.WIRE_CLIMBS_LEFT", leftIsUp > 0 ? 1 : 0);
        Measured.put("Turret.SERVO_RIGHT_END", rightLimit);
        Measured.put("Turret.SERVO_LEFT_END", leftLimit);
        Measured.put("Turret.SERVO_START_POWER", startPower);
        Measured.put("Turret.SERVO_TOP_SPEED", slope * (1 - leastPower));
        Measured.put("Turret.SERVO_MOST_POWER", mostPower);
        Measured.put("Turret.SERVO_BRAKING", braking);
        // Start here. The tries make these three better.
        useLate = 1.2 * late;                                   // a bit too high is better than too low
        usePull = 12;
        useLeast = leastPower;
        useThem();
        Measured.save();
        note = String.format(Locale.US, "line: %.0f degrees per second for all the power, from %.3f on; late %.3f; brakes %.0f; most power %.2f; wire %.3f to %.3f, front %.3f",
                slope, zero, late, braking, mostPower, w.low, w.high, front[1]);
        tries = lateUps = checks = gaveUp = 0;
        best = 1e9;
        startTry();
    }

    private void useThem() {
        useLate = Math.max(0.03, Math.min(0.22, useLate));
        usePull = Math.max(5, Math.min(MOST_PULL, usePull));
        useLeast = Math.max(0.02, Math.min(startPower, useLeast));
        Measured.put("Turret.SERVO_LATE_SECONDS", useLate);
        Measured.put("Turret.SERVO_PULL", usePull);
        Measured.put("Turret.SERVO_LEAST_POWER", useLeast);
    }

    // ---- going to an angle, with the real aiming code

    private void startTry() {
        tries++;
        targets = TUNE_MOVES;
        startAiming(Step.TUNE);
    }

    private void startAiming(Step next) {
        MatchMemory.turretDegrees = angle;
        MatchMemory.turretSeenMillis = System.currentTimeMillis();
        aimer = new TurretServos(hardwareMap, new ArrayList<String>());
        move = -1;                                              // -1: first go to the start
        worstPast = worstOff = worstSeconds = seconds60 = score = 0;
        mostShakes = 0;
        lostSince = -1;
        newMove();
        goTo(next);
    }

    private void newMove() {
        moveFrom = angle;
        past = settled = 0;
        shakes = 0;
        lastWay = 0;
        stepStart = now;
    }

    private double target() {
        double where = step == Step.TUNE ? move < 0 ? -20 : targets[move] - 20 + (targets[move] < 0 ? -targets[move] : 0) : move < 0 ? targets[0] : targets[Math.min(move + 1, targets.length - 1)];
        return Math.max(rightLimit, Math.min(leftLimit, where));
    }

    /** One loop of going to an angle. The turret gets there with the same code TeleOp uses. */
    private void aim() {
        double[] volts = new double[8];
        java.util.Arrays.fill(volts, Double.NaN);
        for (int i = 0; i < 4; i++) volts[i] = wires[i].volts;
        aimer.look(volts, 0, true);
        aimer.turnTo(target(), 0);
        // Exactly where 3.3 volts turns into 0 it can lose track for a moment. If that lasts, this try is over.
        // And a new TurretServos doesn't look at the wire for its first half second.
        if (aimer.canTurn() || move < 0 && sinceStep() < ServoPower.START_SECONDS + 0.1) lostSince = -1;
        else if (lostSince < 0) lostSince = now;
        else if (now - lostSince > 0.4) {
            note = "gave up: " + aimer.getProblem();
            if (aimer.isStuck() || ++gaveUp > 2) {
                halt(aimer.getProblem());
                return;
            }
            worstPast = 99;
            endOfTry();
            return;
        }
        double t = sinceStep(), off = target() - angle, going = Math.signum(target() - moveFrom), push = Math.signum(aimer.getPower());
        past = Math.max(past, -off * going);
        if (Math.abs(off) > CLOSE_ENOUGH) settled = t;
        if (push != 0 && push != lastWay) {                     // the power turned around
            shakes++;
            lastWay = push;
        }
        if (now - saidStayBack > 25) {
            saidStayBack = now;
            telemetry.speak("Stay back. I am still running.");
        }
        double seconds = move < 0 ? 3 : step == Step.TUNE ? TUNE_SECONDS : CHECK_SECONDS;
        if (t < seconds) return;
        if (move >= 0) {
            note = String.format(Locale.US, "%s %.0f to %.0f: there in %.2f s; %.1f past; %.1f off; the power turned around %d times",
                    step, moveFrom, target(), settled, past, off, shakes);
            worstPast = Math.max(worstPast, past);
            worstOff = Math.max(worstOff, Math.abs(off));
            worstSeconds = Math.max(worstSeconds, settled);
            mostShakes = Math.max(mostShakes, shakes);
            score += settled + 0.05 * past;
            if (Math.abs(Math.abs(target() - moveFrom) - 60) < 8) seconds60 = Math.max(seconds60, settled);
        }
        move++;
        boolean over = step == Step.TUNE ? move == targets.length : move == targets.length - 1;
        if (over) endOfTry();
        else newMove();
    }

    private void endOfTry() {
        if (step == Step.TUNE) nextTry();
        else finish();
    }

    /** One try is over. Change one number, and try again. Or take the best one. */
    private void nextTry() {
        boolean good = worstPast < 3.5 && worstOff < CLOSE_ENOUGH && worstSeconds < TUNE_SECONDS - 0.3;
        note += String.format(Locale.US, "; try %d with late %.3f pull %.1f least %.3f is %s: 60 degrees in %.2f s; %.1f past; %.1f off; turned around %d times; score %.2f",
                tries, useLate, usePull, useLeast, good ? "good" : "bad", seconds60, worstPast, worstOff, mostShakes, score);
        if (good && score < best) {
            best = score;
            bestOnes = new double[]{useLate, usePull, useLeast};
        }
        boolean enough = tries >= MOST_TRIES || best < 1e8 && (!good || usePull >= MOST_PULL);
        if (enough && best > 1e8) {
            useLate = 1.2 * late;
            usePull = 6;
            useLeast = leastPower;
            useThem();
            Measured.save();
            halt("It never stood still where it should. Something is loose or rubbing. Send Claude this screen.");
            return;
        }
        if (enough) {
            useLate = bestOnes[0];
            usePull = bestOnes[1];
            useLeast = bestOnes[2];
            useThem();
            startCheck();
            return;
        }
        if (worstPast > 3.5) gentler();
        else if (worstOff > CLOSE_ENOUGH) useLeast += 0.01;
        else if (mostShakes > 7) useLeast -= 0.01;
        else usePull *= 1.3;
        useThem();
        startTry();
    }

    /** It swung past. Mostly that's because the servo is later than we think. */
    private void gentler() {
        if (lateUps++ < 3) useLate += 0.015;
        else usePull *= 0.7;
    }

    /** 10, 30, 60, 120 and up to 180 degrees, there and back, and then home. */
    private void startCheck() {
        checks++;
        double r = rightLimit + 8, l = leftLimit - 8;
        targets = new double[]{r, r + 10, r + 40, r + 100, l, Math.max(r, l - 180), l, r + 100, r + 40, r + 10, r, 0, 20, 0};
        startAiming(Step.CHECK);
    }

    private void finish() {
        boolean good = worstPast < MOST_PAST && worstOff < CLOSE_ENOUGH && worstSeconds < CHECK_SECONDS - 0.3;
        if (!good && checks < 3) {                              // once or twice more, a bit gentler
            useLate += 0.01;
            usePull *= 0.75;
            useThem();
            startCheck();
            return;
        }
        Measured.put("Turret.SERVOS_CHECKED", good ? 1 : 0);
        Measured.save();
        aimer.setPower(0);
        aimer.saveAngle();
        aimer = null;
        servo.setDirection(DcMotorSimple.Direction.FORWARD);
        power = 0;
        awake = true;
        result = String.format(Locale.US, "%s 60 degrees took %.2f s. The worst move went %.1f past, ended %.1f off, and took %.2f s.",
                good ? "GOOD. The turret is tuned and saved." : "NOT GOOD ENOUGH YET. Send Claude this screen.", seconds60, worstPast, worstOff, worstSeconds);
        if (good) hadGood = false;
        if (oldTrim != 0) result += String.format(Locale.US, "\nThe old aim fix (%.0f degrees) is gone, because it was for the old front. Check the aim in 8 Shot Tuner.", oldTrim);
        note = "RESULT " + result.replace('\n', ' ');
        telemetry.speak(good ? "Done. The turret is good." : "Done, but it is not good enough yet.");
        goTo(Step.DONE);
    }

    // ------------------------------------------------------------------ the file and the screen

    private void writeLine() {
        if (file == null) return;
        try {
            file.write(String.format(Locale.US, "%.4f,%s,%.3f,%d,%.3f,%.3f,%.3f,%.3f,%.2f,%.1f,%.1f,%s\n", now, step,
                    aimer != null ? aimer.getPower() * (leftSign == 0 ? 1 : leftSign) : power, awake ? 1 : 0,
                    wires[0].volts, wires[1].volts, wires[2].volts, wires[3].volts, angle, rate,
                    step == Step.GO_THERE ? goal : step == Step.TUNE || step == Step.CHECK ? target() : 0, note.replace(',', ';')));
        } catch (IOException e) {
            file = null;
        }
        note = "";
    }

    private void show() {
        if (step == Step.COUNT_DOWN) {
            telemetry.addLine(String.format(Locale.US, "STAND BACK. It turns by itself in %.0f. Circle stops it.", Math.ceil(COUNT_DOWN_SECONDS - sinceStep())));
        } else if (isRunning()) {
            telemetry.addLine("STAY BACK, it's running by itself. Circle stops it.");
            telemetry.addLine("Now: " + (step == Step.LEAST ? "finding the least power" : step == Step.TUNE ? "tuning, try " + tries : step == Step.CHECK ? "checking its moves"
                    : step == Step.STILL ? "does it stand still?" : "pushes with more and more power"));
        } else {
            String missing = whatIsMissing();
            if (!result.isEmpty()) telemetry.addLine(result);
            if (hadGood) telemetry.addLine("THE OLD \"GOOD\" IS GONE. Go on until it says GOOD again, or tie the turret to the front before you run anything else.");
            if (step == Step.DONE) {
                double jump = jumpFromFront();
                if (Math.abs(jump) < 15) telemetry.addLine(String.format(Locale.US, "TIP: the position wire jumps from 3.3 to 0 volts only %.0f degrees from straight ahead. It works, but it's calmer if you press STOP, lift the servo's gear off, turn it a quarter turn, and run Turret Tune again.", Math.abs(jump)));
                telemetry.addLine("NEXT: press STOP.");
            }
            else telemetry.addLine("NEXT: " + (missing.isEmpty() ? "hands off, everybody back. Somebody says CLEAR. Then press TRIANGLE." : missing));
            telemetry.addLine(String.format(Locale.US, "Ends: %d and %d times (2 each).   Straight: pressed %d times, %s", highVisits, lowVisits, passes.size() + (front == null ? 0 : 1),
                    front == null ? "NOT YET held still" : "and held still"));
            double say = passesSay();
            if (Math.abs(say) > 8) telemetry.addLine(String.format(Locale.US, "Before, you pressed cross %.0f degrees away from where you held it still. Is it really straight there?", Math.abs(say)));
        }
        if (front != null && leftIsUp != 0) {
            double a = (wire().degrees(highEnd) - wire().degrees(front)) * leftIsUp, b = (wire().degrees(lowEnd) - wire().degrees(front)) * leftIsUp;
            telemetry.addLine(String.format(Locale.US, "It points %.0f degrees to its %s.   Ends: %.0f right, %.0f left", Math.abs(angle), angle < 0 ? "RIGHT" : "LEFT", -Math.min(a, b), Math.max(a, b)));
        } else if (wire().travel() > 5) {
            telemetry.addLine(String.format(Locale.US, "It turned %.0f degrees from end to end so far.", wire().degrees(highEnd == null ? wire().mark() : highEnd) - wire().degrees(lowEnd == null ? wire().mark() : lowEnd)));
        } else if (now - lastAnswer < 1 && step == Step.HAND) {
            telemetry.addLine("THE POSITION WIRE HASN'T CHANGED YET. Is it in the Control Hub's ANALOG 0?");
        }
        if (leastLeft > 0 || leastRight > 0) telemetry.addLine(String.format(Locale.US, "Least power: %.2f left, %.2f right", leastLeft, leastRight));
        if (!pushes.isEmpty()) {
            StringBuilder line = new StringBuilder("Speed:");
            for (double p : POWERS) if (speedAt(p) > 0) line.append(String.format(Locale.US, "  %.2f: %.0f", p, speedAt(p)));
            telemetry.addLine(line.toString());
        }
        if (usePull > 0) telemetry.addLine(String.format(Locale.US, "Late %.3f s (uses %.3f).  Brakes %.0f.  Pull %.1f.  Most power %.2f", late, useLate, braking, usePull, mostPower));
    }

    @Override
    public void stop() {
        // A hand may have turned it since, and the next program has to know. Count from the front we saved, not from a cross after that.
        MatchMemory.turretSeenMillis = 0;
        if (tunedFront != null && wire().jumps == 0 && hub != null) {
            MatchMemory.turretDegrees = (wire().degrees(wire().mark()) - wire().degrees(tunedFront)) * tunedUp;
            MatchMemory.turretMayBeOff = Math.min(60, 15 + 0.2 * Math.abs(rate));     // it rolls on for a moment
            MatchMemory.turretSeenMillis = System.currentTimeMillis();
        }
        if (servo != null) {
            servo.setPower(0);
            letGo();
            if (servo instanceof PwmControl) ((PwmControl) servo).setPwmDisable();
        }
        if (file == null) return;
        try {
            file.close();
        } catch (IOException e) {
            // Nothing to do about it. The screen had the answers.
        }
    }
}
