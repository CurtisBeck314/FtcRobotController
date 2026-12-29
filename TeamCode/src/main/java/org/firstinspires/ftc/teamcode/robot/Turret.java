package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;

import java.util.ArrayList;
import java.util.List;

/**
 * Points the shooter. Works with a motor, with a servo, or with no turret at all (then the whole
 * robot turns instead).
 *
 * Our turret turns on two spinning servos right now. Nothing can tell us where they point, so for this code that's
 * "no turret at all". It has to face the front, and getOutOfReach() is how far the robot has to turn.
 *
 * An encoder only knows how far it turned, not where it started. So the turret has to face the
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
    private final List<CRServo> holdStill = new ArrayList<>();      // the two spinning servos, only if HOLD_TURRET_STILL is on
    private double frontTicks;              // what the encoder reads when the turret faces the front
    private double angle;
    private double rate;
    private double target;
    private double targetRate;
    private double outOfReach;
    private double servoSent = -1;
    private boolean asked;                  // a program has asked for an angle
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
        if (Settings.Turret.HOLD_TURRET_STILL) {
            findSpinner(hardwareMap, Settings.Names.TURRET_SPIN_1, problems);
            findSpinner(hardwareMap, Settings.Names.TURRET_SPIN_2, problems);
        }
        if (motor != null) findFront();
    }

    private void findSpinner(HardwareMap hardwareMap, String name, List<String> problems) {
        if (name.isEmpty()) return;
        CRServo spinner = hardwareMap.tryGet(CRServo.class, name);
        if (spinner == null) problems.add("No spinning servo called \"" + name + "\"");
        else holdStill.add(spinner);
    }

    /** Use the front we remember, unless it makes no sense. */
    private void findFront() {
        frontTicks = MatchMemory.turretFrontTicks;
        double before = MatchMemory.turretLastTicks;
        look(0);
        boolean firstTime = Double.isNaN(frontTicks);
        // "Restart Robot" sets every encoder back to 0, but this app keeps running and remembers the old numbers. The
        // turret itself didn't move, so it's still at the angle we saw last.
        boolean encoderRestarted = Math.abs(ticks) < 3 && Math.abs(before) > 30;
        if (!firstTime && encoderRestarted) {
            frontTicks -= before;
            restartedAt = before;
            MatchMemory.turretFrontTicks = frontTicks;
            look(0);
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

    /** The turret is facing the front right now. */
    public void setFrontHere() {
        if (motor == null) return;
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
    }

    /** It might not be broken after all, because its hub was gone for a while. If it is, we'll find out again. */
    public void tryAgain() {
        broken = false;
        MatchMemory.turretBroke = false;
        pushedFor = 0;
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

    /** Nobody is updating the target right now, so stay at the last one. Don't keep going the way it was moving. */
    public void stopFollowing() {
        targetRate = 0;
    }

    /** Read the angle. Call once per loop before anything uses it. */
    public void look(double dt) {
        if (motor != null) {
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
        // Power 0 makes them hold still. Without it they're limp. (The SDK only sends the same power twice a second, so this is cheap.)
        for (CRServo spinner : holdStill) spinner.setPower(0);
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

    /** Let go. */
    public void stop() {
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

    /** True if it was pushing and the encoder didn't move, or the encoder jumped to 0. It's off now, and the whole robot turns to aim. */
    public boolean isBroken() {
        return broken || lost;
    }

    /**
     * How far the robot has to turn (radians, left is positive) before the turret can reach the
     * target. 0 when it already can. With no turret this is just "how far off is the robot".
     */
    public double getOutOfReach() {
        return outOfReach;
    }

    /** Why the front might be wrong, for the Driver Station. Blank if it's fine. */
    public String getFrontProblem() {
        return frontProblem;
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
        return canTurn() ? Math.toRadians(Settings.Turret.MIN_DEGREES) : (isBroken() ? angle : 0);
    }

    /** The farthest left it can point. */
    public double getMax() {
        return canTurn() ? Math.toRadians(Settings.Turret.MAX_DEGREES) : (isBroken() ? angle : 0);
    }

    /** False if there's no turret, or it broke, or it's switched off. Then the whole robot turns to aim. */
    public boolean canTurn() {
        return !isMissing() && !isBroken() && Settings.Switches.TURRET_AIM;
    }

    /** True if there's no turret, or it wasn't found. */
    public boolean isMissing() {
        return motor == null && servo == null;
    }
}
