package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.aim.TurretAngle;
import org.firstinspires.ftc.teamcode.aim.TurretPower;

import java.util.List;
import java.util.Locale;

/**
 * The spinning servo that turns our turret (it can be two), and the position wires that say where it is.
 *
 *   look()     reads both wires. TurretAngle turns the volts into degrees. One wire is enough, the other one is the backup.
 *   turnTo()   goes to an angle and stays there. TurretPower picks the power, and both servos always get the same one, so
 *              they can't fight.
 *
 * It switches itself off when it isn't sure where the turret points, or when it pushes and the turret doesn't go that way. Then the
 * whole robot turns to aim. "Turret Tune" sets all of this up.
 */
public final class TurretServos {
    // Telling a servo something takes about 2 ms, so only do it when the power really changed.
    private static final double SMALLEST_CHANGE = 0.01;
    private static final double REPEAT_SECONDS = 0.6;           // the SDK throws away the same power again for half a second
    /** The turret's angle goes into a file every time it turned this far, so we still know it after a battery swap. */
    private static final double SAVE_DEGREES = 20;
    private static final String FILE = "turret-angle.txt";
    /** Older than this, and somebody could have turned the turret by hand since then. From Auto to TeleOp takes less. */
    private static final double NEW_MILLIS = 12000;
    /** Pushing one way and turning the other way for this long means something is backward. */
    private static final double WRONG_WAY_SECONDS = 0.25;
    private static final double WRONG_WAY_SPEED = 25;
    /** If the wires say nothing for this long, their hub is gone for a moment. The servos may keep turning until it's back. */
    private static final double QUIET_SECONDS = 0.2;
    /** When a hub freezes, the servos keep turning. So never go so fast toward an end that this many seconds of it could reach the chain. */
    private static final double FROZEN_SECONDS = 0.65;
    /** Before the first push a hand can turn the turret. If the wires say nothing for this long, one could have, and we didn't see it. */
    private static final double HAND_SECONDS = 1;
    /** The cable reaches the chain a bit more than this many degrees after our own two ends. */
    private static final double ROOM = 6;

    private final CRServo[] servos = new CRServo[2];
    private final TurretAngle finder = new TurretAngle();
    private final TurretPower pusher = new TurretPower();
    private final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime sinceSent = new ElapsedTime();
    private final ElapsedTime sincePushed = new ElapsedTime();
    private double lastLook;
    private double lastHeard;           // when a wire last said something
    private double leastSent, mostSent;             // the farthest right and left power we sent since then
    private double heardDegrees, heardRate;         // where the turret was then, and how fast it was turning
    private final double[] lastVolts = {Double.NaN, Double.NaN};        // the last thing each wire said that was more than 0
    private final double[] lastReal = new double[2];                    // and when
    private double firstVolts = Double.NaN;         // the first thing a wire said after its hub was quiet
    private boolean quiet;              // both wires say nothing: their hub doesn't answer, or the plug fell out
    private boolean everyHub = true;    // false while one of the hubs doesn't answer. Its servo keeps doing the last thing it heard
    private double strongest;                       // the fastest it could still be turning from the last pushes, in degrees per second
    private double guess = Double.NaN, guessRate;   // where the turret should be by now, going by the power. For when the wires can't tell us
    private boolean started;
    private boolean hasMoved;           // since this program started. Before that, a hand may turn it
    private boolean awake;              // the servos are getting a signal
    private double power;
    private boolean savedIsNew;         // the last program saw the turret just a moment ago
    private double savedDegrees = Double.NaN;
    private double wrongWaySince = -1, wrongWaySpeed;
    private boolean wasStuck;
    private double stuckDegrees = 999;      // where it was the last time it got stuck
    private String quit = "";           // why it switched itself off. Blank if it didn't
    private boolean toldFront;          // the wires say nothing, and somebody told us that it points at the front
    private int returnsSeen = Motor.getHubReturns();

    public TurretServos(HardwareMap hardwareMap, List<String> problems) {
        servos[0] = find(hardwareMap, Settings.Turret.USE_SERVO_1 ? Settings.Names.TURRET_SPIN_1 : "", Settings.Names.TURRET_SPIN_1_REVERSED, problems);
        servos[1] = find(hardwareMap, Settings.Turret.USE_SERVO_2 ? Settings.Names.TURRET_SPIN_2 : "", Settings.Names.TURRET_SPIN_2_REVERSED, problems);
        copySettings();
        for (CRServo servo : servos) ServoPower.turnOn(hardwareMap, servo);         // so the position wires work before anything moves
        clock.reset();
    }

    private static CRServo find(HardwareMap hardwareMap, String name, boolean reversed, List<String> problems) {
        CRServo servo = name.isEmpty() ? null : hardwareMap.tryGet(CRServo.class, name);
        if (servo != null) servo.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        else if (!name.isEmpty()) problems.add("No spinning servo called \"" + name + "\"");
        return servo;
    }

    /** Every servo we use has to be there. With two gears on the turret, one servo alone would have to drag the other one along. */
    public boolean areMissing() {
        boolean one = Settings.Turret.USE_SERVO_1, two = Settings.Turret.USE_SERVO_2;
        return one && servos[0] == null || two && servos[1] == null || !one && !two;
    }

    /** The numbers live in Settings, so there's only one place to change them. */
    private void copySettings() {
        finder.one.front = Settings.Turret.WIRE_FRONT;
        finder.one.low = Settings.Turret.WIRE_LOW;
        finder.one.high = Settings.Turret.WIRE_HIGH;
        finder.two.front = Settings.Turret.BACKUP_FRONT;
        finder.two.low = Settings.Turret.BACKUP_LOW;
        finder.two.high = Settings.Turret.BACKUP_HIGH;
        finder.one.climbsLeft = Settings.Turret.WIRE_CLIMBS_LEFT;
        finder.two.climbsLeft = Settings.Turret.BACKUP_CLIMBS_LEFT;
        finder.hasTwo = Settings.Turret.BACKUP_SOCKET >= 0;
        finder.ownRight = Settings.Turret.SERVO_RIGHT_END;
        finder.ownLeft = Settings.Turret.SERVO_LEFT_END;
        TurretPower.LEAST_POWER = Settings.Turret.SERVO_LEAST_POWER;
        TurretPower.SPEED_AT_FULL_POWER = Settings.Turret.SERVO_TOP_SPEED;
        TurretPower.LATE = Settings.Turret.SERVO_LATE_SECONDS;
        TurretPower.MOST_POWER = Settings.Turret.SERVO_MOST_POWER;
        TurretPower.PULL = Settings.Turret.SERVO_PULL;
        TurretPower.BRAKING = Settings.Turret.SERVO_BRAKING;
    }

    // ------------------------------------------------------------------ where is it?

    /**
     * @param volts       what the 8 analog sockets say. 0 to 3 are on the Control Hub, 4 to 7 on the Expansion Hub
     * @param secondsOld  how long ago they said it. When a hub doesn't answer, one loop can take a quarter second
     * @param hubsAnswer  false while one of the hubs doesn't answer
     */
    public void look(double[] volts, double secondsOld, boolean hubsAnswer) {
        if (clock.seconds() < ServoPower.START_SECONDS) return;         // the servos just got power, so their wires don't tell the truth yet
        double one = orReallyZero(0, read(volts, Settings.Turret.WIRE_SOCKET)), two = orReallyZero(1, read(volts, Settings.Turret.BACKUP_SOCKET));
        double time = clock.seconds() - secondsOld;
        double dt = Math.min(0.1, time - lastLook);
        lastLook = time;
        everyHub = hubsAnswer;
        guessRate += (speedAt(power) - guessRate) * Math.min(1, dt / Settings.Turret.SERVO_LATE_SECONDS);
        guess += guessRate * dt;
        boolean heard = one > TurretAngle.UNPLUGGED || two > TurretAngle.UNPLUGGED;
        quiet = started && time - lastHeard > QUIET_SECONDS;
        boolean unseen = started && !hasMoved && time - lastHeard > HAND_SECONDS;
        if (unseen) forget();
        if (quiet && !heard) {
            firstVolts = Double.NaN;
            return;
        }
        if (!started) {
            savedIsNew = System.currentTimeMillis() - MatchMemory.turretSeenMillis < NEW_MILLIS;
            if (Double.isNaN(MatchMemory.turretDegrees)) MatchMemory.turretDegrees = fromFile();
        }
        if (!started || unseen || !hasMoved && !finder.isGood() && !finder.hasJumped()) {
            started = true;
            TurretAngle.SAVED_FITS = savedIsNew ? MatchMemory.turretMayBeOff : 25;          // the file is a bit old, the memory isn't
            finder.start(time, one, two, MatchMemory.turretDegrees, savedIsNew);
        } else if (quiet) {
            // Right where 3.3 volts turns into 0 one reading can be nonsense. So wait until two in a row say the same.
            double says = one > TurretAngle.UNPLUGGED ? one : two;
            boolean fits = Math.abs(says - firstVolts) < 0.6;
            firstVolts = says;
            if (!fits) return;
            // The servos did one of the things we sent since then, or they stopped. So it's somewhere between these two.
            double most = 1.25 * speedAt(Settings.Turret.SERVO_MOST_POWER) * (time - lastHeard);
            finder.afterSilence(time, one, two, heardDegrees - (leastSent < 0 || heardRate < -20 ? most : 0), heardDegrees + (mostSent > 0 || heardRate > 20 ? most : 0));
            quiet = false;
            if (!finder.isSure()) forget();
        } else {
            finder.look(time, one, two);
        }
        if (heard) {
            toldFront = false;
            lastHeard = time;
            leastSent = Math.min(0, power);
            mostSent = Math.max(0, power);
        }
        if (isSure()) {
            if (heard) {
                guess = heardDegrees = finder.getAngle();
                guessRate = heardRate = finder.getRate();
            }
            // Stuck means somebody is about to turn it by hand. So then the next program shouldn't trust this.
            MatchMemory.turretSeenMillis = pusher.isStuck() ? 0 : System.currentTimeMillis();
            // If the program ends now, it still turns for as long as the servo is late.
            double late = Settings.Turret.SERVO_LATE_SECONDS;
            MatchMemory.turretDegrees = getDegrees() + getDegreesPerSecond() * late;
            // The gears may still be coasting from a push that just ended, and the wire can miss that for a moment.
            strongest = Math.max(Math.abs(speedAt(power)), strongest * Math.max(0, 1 - dt / (2 * late)));
            MatchMemory.turretMayBeOff = Math.min(80, 15 + Math.max(Math.abs(getDegreesPerSecond()), strongest) * late);
            if (!(Math.abs(getDegrees() - savedDegrees) < SAVE_DEGREES)) saveAngle();
        }
    }

    private static double read(double[] volts, double socket) {
        int i = (int) Math.round(socket);
        return i < 0 || i >= volts.length ? Double.NaN : volts[i];
    }

    /**
     * A wire that fell out says 0 volts. But a good one says 0 too, right where 3.3 volts turns into 0, and the turret may stand still there.
     * It was close to that place a moment ago? Then it's a good one.
     */
    private double orReallyZero(int wire, double volts) {
        boolean zero = volts >= 0 && volts <= TurretAngle.UNPLUGGED;
        boolean longAgo = !hasMoved && clock.seconds() - lastReal[wire] > HAND_SECONDS;
        if (zero && !longAgo && (lastVolts[wire] < 0.1 || lastVolts[wire] > 3.2)) return TurretAngle.UNPLUGGED + 0.001;
        if (volts > TurretAngle.UNPLUGGED) {
            lastVolts[wire] = volts;
            lastReal[wire] = clock.seconds();
        }
        return volts;
    }

    private static double fromFile() {
        double[] saved = SmallFile.load(FILE, 1);
        return saved == null ? Double.NaN : saved[0];
    }

    /** It takes no time, because the writing happens in the background. */
    public void saveAngle() {
        if (!isSure() || getDegrees() == savedDegrees) return;
        savedDegrees = getDegrees();
        SmallFile.save(FILE, savedDegrees);
    }

    /** From the front. Left is +. */
    public double getDegrees() {
        return !quiet && finder.isSure() || Double.isNaN(guess) ? finder.getAngle() : guess;     // the wires still know it after the servo quit
    }

    public double getDegreesPerSecond() {
        return finder.getRate();
    }

    /** True when we know where it points. */
    public boolean isSure() {
        return quit.isEmpty() && !quiet && finder.isSure();
    }

    /** Somebody looked, and says that the turret points at the front. False if the wires say that it can't be the front. */
    public boolean someoneChecked() {
        if (quiet || !finder.isGood()) {        // the wires can't tell us, so believe it, and start over
            toldFront = true;
            MatchMemory.turretDegrees = savedDegrees = 0;
            SmallFile.save(FILE, 0);
            started = false;
        } else if (!finder.someoneChecked()) return false;
        if (!finder.isSure()) forget();
        return true;
    }

    /** What we knew before is only a guess now. */
    private void forget() {
        savedIsNew = false;
        MatchMemory.turretSeenMillis = 0;
        guess = Double.NaN;
    }

    /** False when it isn't sure, or it got stuck. Then the servos hold still. */
    public boolean canTurn() {
        return isSure() && !pusher.isStuck();
    }

    public boolean isStuck() {
        return pusher.isStuck();
    }

    /** What's wrong, for the Driver Station. Blank if nothing is. */
    public String getProblem() {
        if (!quit.isEmpty()) return quit + " It stays off, and the whole robot turns to aim. Press STOP, turn the turret to about 45 degrees left, and start again.";
        if (toldFront) return "No signal from the turret's position wire. You said it points at the front, so it stays there and the whole robot turns to aim.";
        if (quiet && !awake) return String.format(Locale.US, "NO SIGNAL FROM THE TURRET'S POSITION WIRE. Push its plug in, and turn the turret a bit. Still nothing? "
                + "Then the whole robot turns to aim. I think the turret points %.0f degrees %s. If it doesn't, point it at the front and hold A for a second.",
                Math.abs(getDegrees()), getDegrees() < 0 ? "RIGHT" : "LEFT");
        if (quiet) return "The turret's position wires say nothing, so it stays off and the whole robot turns to aim. Did their plug fall out?";
        if (pusher.isStuck()) return "The turret got a push and didn't turn. It's off, and the whole robot turns to aim. Is something in its way?";
        // Nobody should reach into a robot that's running.
        if (awake && finder.isGood() && !finder.isSure()) return "Not sure where the turret points, so it stays off and the whole robot turns to aim.";
        return finder.getProblem();
    }

    // ------------------------------------------------------------------ turning it

    /** Go to this angle, and stay there. Call it every loop. */
    public void turnTo(double degrees, double degreesPerSecond) {
        double seconds = sincePushed.seconds();
        sincePushed.reset();
        // It was off for a while, or the other servo doesn't listen right now and holds this one back.
        if (seconds > 0.5 || !everyHub && pusher.isStuck()) pusher.reset();
        quitIfUnsure();
        if (!canTurn()) {
            // Twice in a row without getting anywhere: then the wire sticks, and every try would turn it farther than we know.
            if (pusher.isStuck() && !wasStuck) {
                if (Math.abs(getDegrees() - stuckDegrees) < 5) quit("The turret got a push twice and didn't turn.");
                stuckDegrees = getDegrees();
            }
            wasStuck = pusher.isStuck();
            setPower(0);
            return;
        }
        wasStuck = false;
        double right = Settings.Turret.SERVO_RIGHT_END, left = Settings.Turret.SERVO_LEFT_END;
        double push = pusher.get(degrees, degreesPerSecond, getDegrees(), getDegreesPerSecond(), right, left, seconds);
        // Standing still it needs a bit more to get going, or it would never get close to an end.
        double most = Math.abs(getDegreesPerSecond()) < 8 ? Settings.Turret.SERVO_START_POWER + 0.02 : 0;
        double soon = getDegrees() + getDegreesPerSecond() * Settings.Turret.SERVO_LATE_SECONDS;       // it's still doing what we said a moment ago
        push = Math.min(push, Math.max(most, powerFor((left + ROOM - Math.max(soon, getDegrees())) / FROZEN_SECONDS)));
        push = Math.max(push, -Math.max(most, powerFor((Math.min(soon, getDegrees()) - right + ROOM) / FROZEN_SECONDS)));
        pusher.reallySent(push);
        if (push * power <= 0) wrongWaySince = -1;          // it just got told to turn around, and that takes a moment
        setPower(push);
        // Is it going the wrong way? It may still be rolling from before, but not for long.
        boolean wrongWay = power * getDegreesPerSecond() < 0 && Math.abs(getDegreesPerSecond()) > WRONG_WAY_SPEED;
        if (!wrongWay || !everyHub) wrongWaySince = -1;
        else if (wrongWaySince < 0 || Math.abs(getDegreesPerSecond()) < 0.75 * wrongWaySpeed) {
            wrongWaySince = clock.seconds();            // it's getting slower, so it only rolls on from before
            wrongWaySpeed = Math.abs(getDegreesPerSecond());
        }
        else if (clock.seconds() - wrongWaySince > WRONG_WAY_SECONDS) quit("The turret turned the wrong way. Run Turret Tune again.");
    }

    /** Nobody wants it to turn right now. Call this instead of turnTo(). It holds still. */
    public void rest() {
        quitIfUnsure();
        setPower(0);
    }

    /** Nobody answered before PLAY. So keep it off, or it would start turning as soon as a hand turns it to where we can tell. */
    private void quitIfUnsure() {
        if (quit.isEmpty() && !hasMoved && !quiet && finder.isGood() && !finder.isSure()) quit("Not sure where the turret points.");
    }

    private void quit(String why) {
        quit = why;
        MatchMemory.turretSeenMillis = 0;       // now somebody turns it by hand, so the next program shouldn't trust what we knew
    }

    /** The power that turns it this fast, in degrees per second. */
    private static double powerFor(double speed) {
        if (speed <= 0) return 0;
        return Settings.Turret.SERVO_LEAST_POWER + speed / Settings.Turret.SERVO_TOP_SPEED * (1 - Settings.Turret.SERVO_LEAST_POWER);
    }

    /** The other way around: how fast this power turns it. */
    private static double speedAt(double power) {
        double rest = Math.max(0, Math.abs(power) - Settings.Turret.SERVO_LEAST_POWER);
        return Math.signum(power) * rest / (1 - Settings.Turret.SERVO_LEAST_POWER) * Settings.Turret.SERVO_TOP_SPEED;
    }

    /** It might not be stuck after all, because its hub was gone for a while. */
    public void tryAgain() {
        pusher.reset();
    }

    /** More than 0 turns the turret left. 0 holds it still. */
    public void setPower(double newPower) {
        if (Double.isNaN(newPower)) newPower = 0;
        newPower = Math.max(-1, Math.min(1, newPower));
        boolean hubWasGone = returnsSeen != Motor.getHubReturns();
        boolean stopping = newPower == 0 && power != 0;
        if (awake && !stopping && !hubWasGone && Math.abs(newPower - power) < SMALLEST_CHANGE && sinceSent.seconds() < REPEAT_SECONDS) return;
        // While a hub was gone it missed what we said. The SDK skips the same power again, so say something else first.
        if (hubWasGone) for (CRServo servo : servos) if (servo != null) servo.setPower(newPower + (newPower > 0 ? -0.001 : 0.001));
        returnsSeen = Motor.getHubReturns();
        leastSent = Math.min(leastSent, newPower);
        mostSent = Math.max(mostSent, newPower);
        for (CRServo servo : servos) if (servo != null) servo.setPower(newPower);
        awake = true;
        if (newPower != 0) hasMoved = true;
        power = newPower;
        sinceSent.reset();
    }

    public double getPower() {
        return power;
    }
}
