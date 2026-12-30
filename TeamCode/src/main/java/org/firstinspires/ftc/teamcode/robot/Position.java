package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.shared.Motion;
import org.firstinspires.ftc.teamcode.shared.Pose;

import java.util.List;

/**
 * Where the robot is on the field, from the goBILDA Pinpoint and its two pods.
 *
 * The Pinpoint does its own math about 1500 times a second, even between our programs. So
 * TeleOp doesn't reset it. It just keeps going from where autonomous left off.
 *
 * It only knows how far it moved, not where it started. So until somebody tells it (startAt, moveTo, or
 * keepGoing after another program), isGood() is false and nothing uses it.
 *
 * It also watches itself. If a pod gets unplugged, or the wheels are pushing hard and the
 * numbers don't move at all, isGood() turns false and the robot stops trusting it. If its power
 * blinks, it forgets everything and starts over at zero. We notice the jump and tell it again.
 */
public final class Position {
    private static final Pose ZERO = new Pose(0, 0, 0);
    private static final String NOT_TOLD = "Nobody has said where we are yet.";

    private final GoBildaPinpointDriver pinpoint;
    private final ElapsedTime sinceGoodReading = new ElapsedTime();
    private final ElapsedTime sinceMoved = new ElapsedTime();
    private final ElapsedTime sinceReset = new ElapsedTime();
    private final ElapsedTime sinceSet = new ElapsedTime();

    private Pose pose = ZERO;
    private Pose lastReading = pose;
    private Motion motion = Motion.STOPPED;
    private Pose waitingToSet;          // a pose we still have to give the Pinpoint
    private boolean resetting;
    private boolean skippedLast = true;     // so the very first call reads it
    private final ElapsedTime sinceUpdate = new ElapsedTime();
    private boolean frozen;
    private boolean placed;             // somebody told us where on the field we are
    private int jumps;                  // how many times it lost its place
    private double droveBlind;          // how many seconds we drove since the last time we knew where we were
    private String status = "Not read yet";
    private String whyLost = NOT_TOLD;

    public Position(HardwareMap hardwareMap, List<String> problems) {
        String name = Settings.Names.PINPOINT;
        pinpoint = name.isEmpty() ? null : hardwareMap.tryGet(GoBildaPinpointDriver.class, name);
        if (pinpoint == null) {
            status = "No Pinpoint called \"" + name + "\"";
            problems.add(status + ". Aiming and self-driving are off.");
            return;
        }
        setUp();
    }

    /** Tells the Pinpoint our numbers. "5 Position Check" calls it again after it changes one. */
    public void setUp() {
        if (pinpoint == null) return;
        pinpoint.setOffsets(Settings.Position.FORWARD_POD_LEFT_MM, Settings.Position.SIDEWAYS_POD_FORWARD_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(Settings.Position.FOUR_BAR_PODS
                ? GoBildaOdometryPods.goBILDA_4_BAR_POD : GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        pinpoint.setEncoderDirections(
                Settings.Position.FORWARD_POD_REVERSED ? EncoderDirection.REVERSED : EncoderDirection.FORWARD,
                Settings.Position.SIDEWAYS_POD_REVERSED ? EncoderDirection.REVERSED : EncoderDirection.FORWARD);
        if (Settings.Position.YAW_SCALE != 0) pinpoint.setYawScalar(Settings.Position.YAW_SCALE);
        // Newer Pinpoints add a check number to every message, so a garbled one gets thrown away.
        if (pinpoint.getDeviceVersion() >= 3) pinpoint.setErrorDetectionType(GoBildaPinpointDriver.ErrorDetectionType.CRC);
    }

    /**
     * Start fresh at a known spot. The robot must be sitting still, because this also zeroes the
     * gyro, which takes about a third of a second. Use it at the start of autonomous.
     */
    public void startAt(Pose start) {
        pose = start;
        placed = true;
        whyLost = NOT_TOLD;
        if (pinpoint == null) return;
        pinpoint.resetPosAndIMU();
        resetting = true;
        sinceReset.reset();
        waitingToSet = start;
        motion = Motion.STOPPED;
    }

    /** Correct the position without touching the gyro. Fine to do while driving. */
    public void moveTo(Pose known) {
        pose = known;
        placed = true;
        whyLost = NOT_TOLD;
        if (pinpoint == null) return;
        waitingToSet = known;
    }

    /**
     * The last program knew where it was, and the Pinpoint kept counting in between. So its reading is right, even
     * if somebody bumped the robot. If its power blinked it says zero, and then we use what we remember.
     *
     * But if the two are far apart, somebody moved the robot, or a program that measures from another corner told
     * the Pinpoint something else. (The programs in AUTO do that.) Then we don't know where we are. Returns false.
     */
    public boolean keepGoing(Pose remembered) {
        if (pinpoint == null) return false;
        boolean answered = readPinpoint(0);
        boolean blinked = pose.distanceTo(ZERO) < 3 && remembered.distanceTo(ZERO) > 10;
        if (!answered || blinked) {
            moveTo(remembered);
        } else if (pose.distanceTo(remembered) > 12 || Math.abs(Pose.wrap(pose.heading - remembered.heading)) > Math.toRadians(45)) {
            forget("Somebody moved the robot, or another program ran.");
            return false;
        }
        placed = true;
        return true;
    }

    /** Call once per loop. Expected is how fast the wheels should be moving us, for when the Pinpoint is quiet. */
    public void update(double driveEffort, Motion expected) {
        if (pinpoint == null) return;
        double seconds = sinceUpdate.seconds();
        sinceUpdate.reset();
        // Goes back to 0 with every good reading. A turn is a lot harder to guess than a straight line, so it counts extra.
        if (driveEffort > 0.1) droveBlind += seconds * (1 + Math.max(Math.abs(motion.turn), Math.abs(expected.turn)));
        double quiet = sinceGoodReading.seconds();
        // Reading the Pinpoint takes about 5 ms, the slowest thing we do. So we read it every other
        // loop, and in between we work out where we must be from how fast we were going. (Not in slow loops, or it would be mostly guessing.)
        boolean canSkip = Settings.Position.READ_EVERY_OTHER_LOOP && !resetting && waitingToSet == null && isWorking() && quiet < 0.04;
        skippedLast = canSkip && !skippedLast;
        if (quiet > 0.04) {
            // The robot takes about a fifth of a second to do what the wheels ask.
            double mix = Math.min(1, seconds / 0.2);
            motion = new Motion(motion.vx + (expected.vx - motion.vx) * mix, motion.vy + (expected.vy - motion.vy) * mix,
                    motion.turn + (expected.turn - motion.turn) * mix);
        }
        if (quiet < 1) pose = new Pose(pose.x + motion.vx * seconds, pose.y + motion.vy * seconds,
                Pose.wrap(pose.heading + motion.turn * seconds));
        // Still waiting to tell the Pinpoint where we are? The robot kept moving, so tell it the newest.
        if (waitingToSet != null) waitingToSet = pose;
        // A good reading replaces that guess.
        if (!skippedLast) readPinpoint(driveEffort);
    }

    /** Returns false if there was no reading we can use. */
    private boolean readPinpoint(double driveEffort) {
        pinpoint.update();
        DeviceStatus device = pinpoint.getDeviceStatus();
        status = device.toString();

        if (resetting) {
            // Give the gyro time to finish before we tell it where it is.
            if (sinceReset.seconds() < 0.35 || device != DeviceStatus.READY) return false;
            resetting = false;
        }
        if (waitingToSet != null) {
            setUp();                    // its plug may have been out in INIT, and then it never heard our numbers
            pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, waitingToSet.x, waitingToSet.y,
                    AngleUnit.RADIANS, waitingToSet.heading));
            waitingToSet = null;
            sinceSet.reset();
            return false;               // the next reading will have it
        }
        if (device != DeviceStatus.READY) return false;

        Pose newPose = new Pose(pinpoint.getPosX(DistanceUnit.INCH), pinpoint.getPosY(DistanceUnit.INCH),
                Pose.wrap(pinpoint.getHeading(AngleUnit.RADIANS)));
        if (Double.isNaN(newPose.x) || Double.isNaN(newPose.y) || Double.isNaN(newPose.heading)) return false;

        if (placed && lostItsPlace(newPose)) {
            // Tell it everything again, and put it back where it was. Give it a moment before doing that twice.
            if (sinceSet.seconds() > 0.2) {
                jumps++;
                setUp();
                // But if somebody drove around while it was off, where it was is wrong now. Then it's lost until they reset it.
                if (droveBlind > 0.35) forget("The Pinpoint started over while we were driving. Check its wire.");
                else moveTo(pose);
            }
            return false;
        }
        sinceGoodReading.reset();
        droveBlind = 0;

        if (driveEffort < 0.25 || newPose.distanceTo(lastReading) > 0.002
                || Math.abs(Pose.wrap(newPose.heading - lastReading.heading)) > 0.0003) sinceMoved.reset();
        frozen = sinceMoved.seconds() > 3.0;        // leaning on a wall for a second or two is normal

        pose = newPose;
        lastReading = newPose;
        Motion newMotion = new Motion(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH),
                pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS));
        // NaN ("not a number") spreads into everything it touches, so never let one in.
        if (!Double.isNaN(newMotion.vx + newMotion.vy + newMotion.turn)) motion = newMotion;
        return true;
    }

    /**
     * Did the numbers jump somewhere the robot can't be? If the Pinpoint's power blinks, it starts over at zero. Zero
     * is the middle of the field, under the hive, so we're never really there. Or it went farther than we can drive.
     */
    private boolean lostItsPlace(Pose reading) {
        double jump = reading.distanceTo(pose);
        boolean backToZero = jump > 10 && reading.distanceTo(ZERO) < 8;
        return backToZero || jump > 10 + 100 * sinceGoodReading.seconds();
    }

    public Pose getPose() {
        return pose;
    }

    public Motion getMotion() {
        return motion;
    }

    /** False when nobody should trust the position. */
    public boolean isGood() {
        return Settings.Position.CHECKED && isWorking();
    }

    /** Stop using the position until somebody tells us where we are again. Why goes on the Driver Station. */
    public void forget(String why) {
        placed = false;
        whyLost = why;
    }

    public String getWhyLost() {
        return whyLost;
    }

    /** The same, except the pods might still be wired backward. Only for "5 Position Check", which finds that out. */
    public boolean isWorking() {
        return pinpoint != null && placed && !resetting && !frozen && sinceGoodReading.seconds() < 0.25;
    }

    /** What the Pinpoint multiplies its heading by. The factory sets it a little different for each one. */
    public double getYawScale() {
        double scale = pinpoint == null ? 1 : pinpoint.getYawScalar();
        return scale > 0.9 && scale < 1.1 ? scale : 1;
    }

    /** What the Pinpoint says about itself, for the Driver Station. */
    public String getStatus() {
        if (pinpoint == null) return status;
        if (frozen) return "Wheels are pushing but the numbers aren't moving. Check the pods.";
        if (!Settings.Position.CHECKED) {
            return (status.equals("READY") ? "" : status + ". ") + "Do parts 1 and 2 of \"5 Position Check\" first.";
        }
        if (!placed) return whyLost;
        return status;
    }

    /** Why isWorking() says no, and what to do about it. For the checks. */
    public String getProblem() {
        if (frozen) return "Wheels are pushing but the numbers aren't moving. Check the pods.";
        if (status.equals("READY")) return placed ? "The Pinpoint didn't answer for a moment. Check its wire." : whyLost;
        return "The Pinpoint says " + status + "\nX is the forward pod's wire, Y is the other pod's. Push it in.";
    }

    /** How many times it lost its place in the middle of a program. More than 0 means a loose wire. */
    public int getJumps() {
        return jumps;
    }

    public boolean isMissing() {
        return pinpoint == null;
    }
}
