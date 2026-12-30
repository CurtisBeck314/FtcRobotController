package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;

import java.util.List;
import java.util.Locale;

/**
 * Points the shooter. Ours turns with one spinning servo that has a position wire (see TurretServos). It also works with a motor, with a
 * normal servo, or with no turret at all. Then the whole robot turns instead, and getOutOfReach() is how far.
 *
 * Our servos don't get used until "Turret Tune" has set them up. Until then it's "no turret at all", and the turret has to
 * face the front.
 *
 * The rest of this is about a turret with a MOTOR. An encoder only knows how far it turned, not where it started. So the turret has to face the
 * front the first time you press INIT after turning the robot on. After that it remembers where
 * front is, for every program, until the robot is turned off. If it ever gets it wrong, turn the
 * turret to the front by hand and hold A for a second during INIT (that calls setFrontHere).
 *
 * It never moves until a program asks for an angle. If it's pushing and the encoder doesn't move, the wire
 * came out or it's jammed. Then it shuts itself off, because it can't tell how close it is to its end. It does the
 * same if the encoder jumps to 0, because then the hub's power blinked and it forgot where the turret was.
 *
 * All angles are radians in the code and degrees in Settings.
 */
public final class Turret {
    private final Motor motor;              // null if it isn't a motor
    private final Servo servo;              // null if it isn't a servo
    private final TurretServos spinners;    // our spinning servos. null until they've been checked
    private final TurretServos holdStill;   // the same ones, if all they have to do is stand still (HOLD_TURRET_STILL). Or null
    private double frontTicks;              // what the encoder reads when the turret faces the front
    private double angle;
    private double rate;
    private double target;
    private double targetRate;
    private double outOfReach;
    private double servoSent = -1;
    private boolean asked;                  // a program has asked for an angle
    private boolean leftAlone;              // this program never turns it
    private boolean broken;                 // pushing, but the encoder doesn't move
    private boolean lost;                   // the encoder jumped to 0, so we can't tell where the turret points
    private double restartedAt;             // what the encoder said before we thought the robot restarted. 0 if it didn't
    private String frontProblem = "";       // why the front might be wrong. Blank once somebody holds A in INIT
    private double ticks;
    private double lastReading;             // the same, but also while it's lost
    private final ElapsedTime sinceLook = new ElapsedTime();
    private double pushedFor;               // how long and how hard we've pushed since the encoder last moved
    private final ElapsedTime sinceAct = new ElapsedTime();

    public Turret(HardwareMap hardwareMap, List<String> problems) {
        Motor foundMotor = null;
        Servo foundServo = null;
        if (!Settings.Names.TURRET_MOTOR.isEmpty()) {
            foundMotor = new Motor(hardwareMap, Settings.Names.TURRET_MOTOR, Settings.Names.TURRET_MOTOR_REVERSED, false, problems);
            if (!foundMotor.isMissing() && !Settings.Turret.CHECKED) {
                problems.add("The turret won't move until you run \"7 Turret Check\".");
                foundMotor = null;
            } else if (foundMotor.isMissing()) foundMotor = null;
        } else if (!Settings.Names.TURRET_SERVO.isEmpty()) {
            foundServo = hardwareMap.tryGet(Servo.class, Settings.Names.TURRET_SERVO);
            if (foundServo == null) problems.add("No servo called \"" + Settings.Names.TURRET_SERVO + "\"");
        }
        motor = foundMotor;
        servo = foundServo;
        boolean useThem = motor == null && servo == null && Settings.Turret.SERVOS_CHECKED;
        TurretServos found = useThem || Settings.Turret.HOLD_TURRET_STILL ? new TurretServos(hardwareMap, problems) : null;
        spinners = useThem && !found.areMissing() ? found : null;
        holdStill = spinners == null ? found : null;
        if (motor != null) findFront();
    }

    /** Use the front we remember, unless it makes no sense. */
    private void findFront() {
        frontTicks = MatchMemory.turretFrontTicks;
        double before = MatchMemory.turretLastTicks;
        look(0, null, 0, true);
        boolean firstTime = Double.isNaN(frontTicks);
        // "Restart Robot" sets every encoder back to 0, but this app keeps running and remembers the old numbers. The
        // turret itself didn't move, so it's still at the angle we saw last.
        boolean encoderRestarted = Math.abs(ticks) < 3 && Math.abs(before) > 30;
        if (!firstTime && encoderRestarted) {
            frontTicks -= before;
            restartedAt = before;
            MatchMemory.turretFrontTicks = frontTicks;
            look(0, null, 0, true);
            frontProblem = "The robot restarted. If the turret's angle here is wrong, turn it to the front by hand, then HOLD A for a second during INIT.";
        }
        boolean possible = Math.toDegrees(angle) > Settings.Turret.MIN_DEGREES - 15
                && Math.toDegrees(angle) < Settings.Turret.MAX_DEGREES + 15;
        if (firstTime || !possible) {
            setFrontHere();
            // After a battery swap the turret is usually still where the last match left it, and then every shot would miss.
            frontProblem = firstTime ? "The robot was just turned on, so it thinks the turret is facing the FRONT. If it isn't, turn it to the front by hand, then HOLD A for a second during INIT."
                    : "The turret lost its front. Turn it to the front by hand, then HOLD A for a second during INIT.";
        } else if (MatchMemory.turretBroke) {
            broken = true;
            frontProblem = "The turret quit in the last program, so it stays off. Check its encoder wire, turn it to the front by hand, then HOLD A for a second during INIT.";
        }
    }

    /** For a program that never turns our turret. Then it doesn't matter where it points, so don't ask, and A is just a button. */
    public void leaveAlone() {
        leftAlone = spinners != null;
    }

    public boolean isLeftAlone() {
        return leftAlone;
    }

    /**
     * The turret is facing the front right now. (Our servos know that by themselves. They only ask when they aren't sure.)
     *
     * @return true if that settled it. False to call this again while A is still held
     */
    public boolean setFrontHere() {
        if (spinners != null) return spinners.someoneChecked();
        if (motor == null) return true;
        frontTicks = motor.getTicks();
        MatchMemory.turretFrontTicks = frontTicks;
        MatchMemory.turretLastTicks = frontTicks;
        MatchMemory.turretBroke = false;
        lastReading = frontTicks;
        restartedAt = 0;
        frontProblem = "";
        angle = 0;
        broken = false;
        lost = false;
        return false;
    }

    /** It might not be broken after all, because its hub was gone for a while. If it is, we'll find out again. */
    public void tryAgain() {
        broken = false;
        MatchMemory.turretBroke = false;
        pushedFor = 0;
        if (spinners != null) spinners.tryAgain();
    }

    /**
     * Ask for an angle. If the turret can't reach it, it goes as far as it can, and
     * getOutOfReach() says how far the robot itself has to turn to make up the rest.
     *
     * @param newRate how fast that angle is changing, in radians per second
     */
    public void setTarget(double wantedAngle, double newRate) {
        asked = true;
        double min = getMin();
        double max = getMax();

        // 170 degrees and -190 degrees point the same way. Pick the closest one we can reach.
        double best = Double.NaN;
        double closest = 0;
        double closestMiss = 0;
        double lowestCost = Double.MAX_VALUE;
        for (int turns = -1; turns <= 1; turns++) {
            double option = wantedAngle + turns * 2 * Math.PI;
            double reachable = Math.max(min, Math.min(max, option));
            double miss = option - reachable;
            if (miss == 0 && (Double.isNaN(best) || Math.abs(option - angle) < Math.abs(best - angle))) best = option;
            // Facing away from the hive, both ends are about as close. So stay at the end we're at, unless the other one is
            // a lot better. Or it would whip back and forth.
            double cost = Math.abs(miss) + (Math.abs(reachable - angle) > 1 ? 0.5 : 0);
            if (cost < lowestCost) {
                lowestCost = cost;
                closestMiss = miss;
                closest = reachable;
            }
        }
        if (Double.isNaN(best)) {
            target = closest;
            targetRate = 0;
            outOfReach = closestMiss;
        } else {
            target = best;
            targetRate = newRate;
            outOfReach = 0;
        }
    }

    /** Hold still right where it is, until somebody calls setTarget() again. */
    public void holdStill() {
        stop();
        asked = false;
        target = angle;
        targetRate = 0;
    }

    /** Nobody is updating the target right now, so stay at the last one. Don't keep going the way it was moving. */
    public void stopFollowing() {
        targetRate = 0;
    }

    /**
     * Read the angle. Call once per loop before anything uses it.
     *
     * @param analogVolts what the hubs' analog sockets say. Only our servos' position wires use them
     * @param secondsOld  how long ago they said it
     * @param everyHub    false while one of the hubs doesn't answer
     */
    public void look(double dt, double[] analogVolts, double secondsOld, boolean everyHub) {
        if (spinners != null) {
            spinners.look(analogVolts, secondsOld, everyHub);
            angle = Math.toRadians(spinners.getDegrees());
            rate = Math.toRadians(spinners.getDegreesPerSecond());
        } else if (motor != null) {
            double radiansPerTick = 2 * Math.PI / Settings.Turret.TICKS_PER_TURN;
            double newTicks = motor.getTicks();
            if (restartedAt != 0 && !asked && Math.abs(lastReading) < 3 && Math.abs(newTicks - restartedAt) < 3) {
                // The old number is back, so nothing restarted. The hub just didn't answer when we pressed INIT.
                frontTicks += restartedAt;
                MatchMemory.turretFrontTicks = frontTicks;
                restartedAt = 0;
                lastReading = newTicks;
                frontProblem = "";
            }
            // No turret goes this far in one loop. (A hub that doesn't answer says 0 too. When it's back, so is the old number.)
            double mostDegrees = Math.min(25, 10 + 500 * sinceLook.seconds());
            boolean jumped = Math.abs(newTicks - lastReading) * radiansPerTick > Math.toRadians(mostDegrees);
            sinceLook.reset();
            lastReading = newTicks;
            if (jumped) lost = !lost && Math.abs(newTicks) < 3;
            if (lost) {
                rate = 0;
                return;
            }
            if (newTicks != ticks) pushedFor = 0;
            ticks = newTicks;
            MatchMemory.turretLastTicks = ticks;
            angle = (ticks - frontTicks) * radiansPerTick;
            rate = motor.getTicksPerSecond() * radiansPerTick;
        } else if (servo != null) {
            // A servo can't tell us where it is, so assume it turns about 300 degrees per second.
            double most = Math.toRadians(300) * dt;
            double step = Math.max(-most, Math.min(most, target - angle));
            angle += step;
            rate = dt > 0 ? step / dt : 0;
        }
    }

    /** Move toward the target. Call once per loop, only while the match is running. */
    public void act() {
        if (holdStill != null) holdStill.setPower(0);       // power 0 makes them hold still. Without it they're limp
        if (spinners != null) {
            if (asked) spinners.turnTo(Math.toDegrees(target), Math.toDegrees(targetRate));
            else if (leftAlone) spinners.setPower(0);
            else spinners.rest();
            return;
        }
        // If we can't tell where it points, the next program can't either. (With the turret left out, we don't know anything new.)
        if (motor != null) MatchMemory.turretBroke = isBroken();
        if (!asked) return;
        // Pushing for a quarter second at 0.3 power has to move it. At 0.15 power, wait twice as long. Less than that
        // might really not be enough to move it, so it doesn't count.
        double push = Math.abs(motorPower());
        if (push < 3 * Settings.Turret.KS) pushedFor = 0;
        else pushedFor += Math.min(0.3, push) * Math.min(0.1, sinceAct.seconds());
        sinceAct.reset();
        if (pushedFor > 0.3 * 0.25) broken = true;
        if (isBroken()) {
            stop();
            return;
        }
        if (motor != null) {
            double degrees = Math.toDegrees(angle);
            double power = powerFor(Math.toDegrees(target) - degrees, Math.toDegrees(targetRate));
            // Never go faster toward an end of its travel than if it had to stop right there.
            power = Math.min(power, powerFor(Settings.Turret.MAX_DEGREES - degrees, 0));
            power = Math.max(power, powerFor(Settings.Turret.MIN_DEGREES - degrees, 0));
            motor.setPower(Math.max(-Settings.Turret.MAX_POWER, Math.min(Settings.Turret.MAX_POWER, power)));
        } else if (servo != null) {
            double position = Settings.Turret.SERVO_MIDDLE + Math.toDegrees(target) * Settings.Turret.SERVO_PER_DEGREE;
            position = Math.max(0, Math.min(1, position));
            if (Math.abs(position - servoSent) > 0.0015) {
                servo.setPosition(position);
                servoSent = position;
            }
        }
    }

    /** The power to turn this many more degrees, and be going at this rate (degrees per second) when it gets there. */
    private double powerFor(double offDegrees, double wantRate) {
        return Settings.Turret.KP * offDegrees
                + Settings.Turret.KD * (wantRate - Math.toDegrees(rate))
                + Settings.Turret.KV * wantRate
                // A push to beat friction. It fades to nothing close in, so the turret doesn't buzz.
                + Settings.Turret.KS * Math.max(-1, Math.min(1, offDegrees / 0.7));
    }

    /** Stop turning. */
    public void stop() {
        if (spinners != null && asked) spinners.setPower(0);
        if (motor != null) motor.setPower(0);
    }

    private double motorPower() {
        return motor == null ? 0 : motor.getPower();
    }

    /** True when it points the right way. With no turret, that's when the whole robot does. */
    public boolean isReady() {
        return Math.abs(target - angle) + Math.abs(outOfReach) < Math.toRadians(Settings.Turret.READY_DEGREES);
    }

    /** True when it's done turning, even if it stopped at the end of its travel because the target is farther than that. */
    public boolean isAsCloseAsItGets() {
        return !canTurn() || Math.abs(target - angle) < Math.toRadians(Settings.Turret.READY_DEGREES);
    }

    /** True for our spinning servos. */
    public boolean hasWires() {
        return spinners != null;
    }

    /** The program is over, so remember where it points. */
    public void remember() {
        if (spinners != null) spinners.saveAngle();
    }

    /** True if it was pushing and it didn't turn, or we don't know where it points. It's off now, and the whole robot turns to aim. */
    public boolean isBroken() {
        return broken || lost || spinners != null && !spinners.canTurn();
    }

    /**
     * How far the robot has to turn (radians, left is positive) before the turret can reach the
     * target. 0 when it already can. With no turret this is just "how far off is the robot".
     */
    public double getOutOfReach() {
        return outOfReach;
    }

    /** Where it points, for the Driver Station during INIT. */
    public String describe() {
        double degrees = Math.toDegrees(angle);
        if (spinners == null) return String.format(Locale.US, "%.0f degrees. If it's really facing FRONT, HOLD A for a second.", degrees);
        return String.format(Locale.US, "points %.0f degrees to its %s%s", Math.abs(degrees), degrees < 0 ? "RIGHT" : "LEFT", spinners.isSure() ? "" : "   (JUST A GUESS)");
    }

    /** What's wrong with it, for the Driver Station. Blank if it's fine. */
    public String getProblem() {
        if (leftAlone) return "";
        if (spinners != null) return spinners.getProblem();
        return isBroken() ? "The turret isn't moving, or its encoder stopped or started over. It's off, and the whole robot turns to aim. " + frontProblem : frontProblem;
    }

    public double getAngle() {
        return angle;
    }

    public double getRate() {
        return rate;
    }

    public double getTarget() {
        return target;
    }

    /** The farthest right it can point, in radians. If it can't turn, this and getMax() are the one way it does point. */
    public double getMin() {
        return canTurn() ? Math.toRadians(spinners != null ? Settings.Turret.SERVO_RIGHT_END : Settings.Turret.MIN_DEGREES) : (isBroken() ? angle : 0);
    }

    /** The farthest left it can point. */
    public double getMax() {
        return canTurn() ? Math.toRadians(spinners != null ? Settings.Turret.SERVO_LEFT_END : Settings.Turret.MAX_DEGREES) : (isBroken() ? angle : 0);
    }

    /** False if there's no turret, or it broke, or it's switched off. Then the whole robot turns to aim. */
    public boolean canTurn() {
        return !isMissing() && !isBroken() && Settings.Switches.TURRET_AIM;
    }

    /** True if there's no turret, or it wasn't found. */
    public boolean isMissing() {
        return motor == null && servo == null && spinners == null;
    }
}
