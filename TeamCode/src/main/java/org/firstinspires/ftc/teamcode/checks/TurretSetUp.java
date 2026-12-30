package org.firstinspires.ftc.teamcode.checks;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.MatchMemory;
import org.firstinspires.ftc.teamcode.robot.Measured;
import org.firstinspires.ftc.teamcode.robot.TurretServos;

import java.util.ArrayList;
import java.util.Locale;

/**
 * The last part of "Turret Servo Check". It puts everything the check found out into Settings, and then tries the real aiming code:
 *
 *   1. Slowly to the right and then to the left, one whole turn of the servos. Now it knows the least and the most each position
 *      wire ever says.
 *   2. It aims at a few angles, the same way TeleOp does. If the turret wiggles, it makes itself gentler and tries again.
 *   3. If that went well, it saves all of it and sets SERVOS_CHECKED. From then on the main programs aim with the turret.
 */
final class TurretSetUp {
    private static final double SLOW = 45;                      // degrees per second
    private static final double RIGHT = -65, LEFT = 118;        // a bit more than half a turn of the turret, so more than one turn of a servo
    private static final double[] TARGETS = {45, -45, 100, 0};
    private static final double SECONDS_EACH = 1.8;
    private static final double MOST_PAST = 5;                  // degrees past the target
    private static final double GENTLER = 0.7;
    private static final double GENTLEST = 4;

    private final HardwareMap hardwareMap;
    private final double[] least = new double[8], most = new double[8];
    private final int main, backup;                             // the two sockets, 0 to 7. backup is -1 if there's no second wire
    private int step;                                           // 0 to the right, 1 to the left, then one for each target
    private double stepStart = Double.NaN;
    private double from;
    private double lastMoved, lastDegrees;
    private double farthestPast, settled, slowest, mostPast;
    private TurretServos servos;                                // the real aiming code. null in the first two steps
    private String result = "";
    private boolean done;

    /**
     * @param uses       which of the two servos have a gear on the turret
     * @param frontVolts what the 8 sockets say when the turret faces the front
     * @param mainClimbs true if the volts of the main wire go up when the turret turns left. The same for backupClimbs
     * @param reversed   true for a servo where more power turns the turret right
     * @param power      the powers from the SWEEP, and how fast the turret went at each one
     */
    TurretSetUp(HardwareMap hardwareMap, boolean[] uses, int main, int backup, double[] frontVolts, boolean mainClimbs, boolean backupClimbs, boolean[] reversed,
                double[] power, double[] speed, double startPower, double late) {
        this.hardwareMap = hardwareMap;
        this.main = main;
        this.backup = backup;
        for (int i = 0; i < 8; i++) least[i] = 9;
        // The programs leave the turret alone until all of this is done and saved.
        Measured.put("Turret.SERVOS_CHECKED", 0);
        Measured.put("Turret.USE_SERVO_1", uses[0] ? 1 : 0);
        Measured.put("Turret.USE_SERVO_2", uses[1] ? 1 : 0);
        Measured.put("Names.TURRET_SPIN_1_REVERSED", reversed[0] ? 1 : 0);
        Measured.put("Names.TURRET_SPIN_2_REVERSED", reversed[1] ? 1 : 0);
        Measured.put("Turret.WIRE_SOCKET", main);
        Measured.put("Turret.BACKUP_SOCKET", backup);
        Measured.put("Turret.WIRE_FRONT", frontVolts[main]);
        if (backup >= 0) Measured.put("Turret.BACKUP_FRONT", frontVolts[backup]);
        Measured.put("Turret.WIRE_CLIMBS_LEFT", mainClimbs ? 1 : 0);
        Measured.put("Turret.BACKUP_CLIMBS_LEFT", backupClimbs ? 1 : 0);
        Measured.put("Turret.SERVO_LATE_SECONDS", Math.max(0.03, Math.min(0.12, late)));
        // Speed goes up in a straight line with power, until the servo is at its fastest. So only use the slow ones.
        int fast = speed[2] > 0.85 * speed[1] * power[2] / power[1] ? 2 : 1;
        double each = Math.max(50, (speed[fast] - speed[0]) / (power[fast] - power[0]));      // degrees per second for all the power there is
        double leastPower = Math.max(0.02, Math.min(startPower, power[0] - speed[0] / each));
        Measured.put("Turret.SERVO_LEAST_POWER", leastPower);
        Measured.put("Turret.SERVO_TOP_SPEED", each * (1 - leastPower));
    }

    /**
     * Call it every loop while somebody holds the button.
     *
     * @param degrees where the turret is, the way the check itself counts it
     * @return the power for the servos, + is left. NaN when the real aiming code is already doing that
     */
    double loop(double seconds, double degrees, double[] volts) {
        if (Double.isNaN(stepStart)) {
            stepStart = lastMoved = seconds;
            lastDegrees = degrees;
        }
        return servos == null ? wholeTurn(seconds, degrees, volts) : aim(seconds, volts);
    }

    private double wholeTurn(double seconds, double degrees, double[] volts) {
        for (int i = 0; i < 8; i++) {
            if (step != 1 || Double.isNaN(volts[i])) continue;
            least[i] = Math.min(least[i], volts[i]);
            most[i] = Math.max(most[i], volts[i]);
        }
        if (Math.abs(degrees - lastDegrees) > 3) {
            lastDegrees = degrees;
            lastMoved = seconds;
        }
        if (seconds - lastMoved > 1.2) return finish("It got STUCK.");
        double power = Settings.Turret.SERVO_LEAST_POWER + SLOW / Settings.Turret.SERVO_TOP_SPEED * (1 - Settings.Turret.SERVO_LEAST_POWER);
        if (step == 0) {
            if (degrees > RIGHT) return -power;
            step = 1;
        }
        if (degrees < LEFT) return power;
        Measured.put("Turret.WIRE_LOW", least[main]);
        Measured.put("Turret.WIRE_HIGH", most[main]);
        if (backup >= 0) {
            Measured.put("Turret.BACKUP_LOW", least[backup]);
            Measured.put("Turret.BACKUP_HIGH", most[backup]);
        }
        if (most[main] - least[main] < 2) return finish("The position wire only went from " + round(least[main]) + " to " + round(most[main]) + " volts.");
        MatchMemory.turretDegrees = degrees;
        MatchMemory.turretFromFile = false;
        servos = new TurretServos(hardwareMap, new ArrayList<String>());
        nextTarget(seconds, degrees);
        return Double.NaN;
    }

    private void nextTarget(double seconds, double degrees) {
        step++;
        stepStart = seconds;
        from = degrees;
        farthestPast = settled = 0;
    }

    private double aim(double seconds, double[] volts) {
        servos.look(volts, 0, true);
        double target = TARGETS[step - 2], degrees = servos.getDegrees(), off = target - degrees;
        servos.turnTo(target, 0);
        if (!servos.canTurn()) return finish(servos.getProblem());
        double sinceStart = seconds - stepStart;
        farthestPast = Math.max(farthestPast, -off * Math.signum(target - from));
        if (Math.abs(off) > Settings.Turret.READY_DEGREES) settled = sinceStart;
        if (sinceStart < SECONDS_EACH) return Double.NaN;

        boolean good = farthestPast < MOST_PAST && settled < SECONDS_EACH - 0.3;
        if (!good && Settings.Turret.SERVO_PULL * GENTLER < GENTLEST) return finish("It never stood still where it should. Something is loose or rubbing.");
        if (!good) {
            Measured.put("Turret.SERVO_PULL", Settings.Turret.SERVO_PULL * GENTLER);
            servos = new TurretServos(hardwareMap, new ArrayList<String>());       // the new number counts from here
            step = 1;
            slowest = mostPast = 0;
        } else {
            slowest = Math.max(slowest, settled);
            mostPast = Math.max(mostPast, farthestPast);
        }
        if (step - 1 == TARGETS.length) {
            Measured.put("Turret.SERVOS_CHECKED", 1);
            Measured.save();
            done = true;
            return finish(String.format(Locale.US, "The turret is SET UP. TeleOp and Auto aim with it from now on. It needed %.1f s at most and went %.1f degrees past.", slowest, mostPast));
        }
        nextTarget(seconds, degrees);
        return Double.NaN;
    }

    private double finish(String why) {
        result = why;
        stop();
        return 0;
    }

    /** Not blank when it's over, good or bad. */
    String getResult() {
        return result;
    }

    /** What the real aiming code tells the servos. */
    double getPower() {
        return servos == null ? 0 : servos.getPower();
    }

    boolean isDone() {
        return done;
    }

    void stop() {
        if (servos == null) return;
        servos.saveAngle();
        servos.goLimp();
    }

    private static String round(double volts) {
        return String.format(Locale.US, "%.2f", volts);
    }
}
