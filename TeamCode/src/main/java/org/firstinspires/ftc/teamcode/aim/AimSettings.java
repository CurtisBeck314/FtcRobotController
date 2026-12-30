package org.firstinspires.ftc.teamcode.aim;

/**
 * EVERY number the aiming code uses, in one place.
 *
 * GUESS    = made up to get started. Measure it on the robot before trusting it.
 * RULES    = from the BIOBUZZ manual (Team Update 15).
 * MEASURED = came from a test on our robot. Write the date next to it.
 *
 * Units: inches, radians, seconds. Wheel speed is RPM of the shooter wheel itself.
 * After changing anything in the "how the ball leaves" or "in the air" groups, restart the program
 * (or call aimer.rebuild()), because the shot table is worked out once at the start.
 *
 * Don't change turretForward, turretLeft, turretMin, turretMax or wheelMaxRpm here. They get copied from
 * Settings.java every loop (see robot/SmartAim.java), so change them there: Turret and Shooter.MAX_RPM.
 */
public class AimSettings {

    // ---------------------------------------------------------------- the shooter on the robot
    /** GUESS. Centre of the turret, measured from the centre of the robot. Forward is +, left is +. */
    public static double turretForward = 0.0;
    public static double turretLeft = 0.0;
    /** GUESS. How far in front of the turret centre the ball is when it leaves the wheels. */
    public static double exitForward = 4.0;
    /** GUESS. Height of the ball's middle above the tiles when it leaves the wheels. */
    public static double exitHeight = 15.0;
    /** GUESS. How far the turret can turn from straight ahead: right is -, left is +. */
    public static double turretMin = Math.toRadians(-170);
    public static double turretMax = Math.toRadians(170);
    /**
     * GUESS. How far behind its orders the turret runs, in seconds. The orders go out this much early.
     * 0 with TurretPower, because that one already looks ahead by itself.
     */
    public static double turretLag = 0.06;
    /** GUESS. When the turret is nearly there, the last bit shrinks to a third in this many seconds. 1 / TurretPower.PULL. */
    public static double turretSettle = 0.06;

    // ---------------------------------------------------------------- how the ball leaves
    /** GUESS. Upward angle of the shot, measured from level. */
    public static double launchAngle = Math.toRadians(62);
    /** GUESS. Extra upward angle for each RPM. Zero until the video data says otherwise. */
    public static double launchAnglePerRpm = 0.0;
    /** GUESS. Ball speed (inches per second) = ballSpeedPerRpm * RPM + ballSpeedOffset. */
    public static double ballSpeedPerRpm = 0.085;
    public static double ballSpeedOffset = 0.0;
    /** GUESS. The ball leaves this far to the left of where the turret points. */
    public static double launchSide = 0.0;
    /** The slowest and fastest we ever ask the wheel to go. */
    public static double wheelMinRpm = 500;
    public static double wheelMaxRpm = 5000;

    // ---------------------------------------------------------------- the ball in the air
    /**
     * GUESS until the video fit. Air drag: the ball slows by drag * speed * speed. Per inch.
     * 0.00115 is worked out from tests of pickleballs, which are nearly the same size, weight and holes as POLLEN.
     * It could really be anywhere from 0.0009 to 0.0014. NECTAR should be near 0.00134.
     */
    public static double drag = 0.00115;
    /** GUESS until the video fit. Lift from backspin, same units. About 0 with front and back rollers. */
    public static double lift = 0.0;
    /** RULES. POLLEN is about 2.8 inches across. */
    public static double ballRadius = 1.4;

    // ---------------------------------------------------------------- where in the opening to aim
    /** Inches up the tilted opening from its bottom edge. Chosen by the simulator (see RESULTS.md in the project files, folder aim). */
    public static double aimUp = 6.0;

    // ---------------------------------------------------------------- how much shots scatter
    /** GUESS. Usual shot-to-shot error with everything steady. The video data replaces these. */
    public static double speedScatter = 0.015;                       // fraction of ball speed
    public static double angleScatter = Math.toRadians(1.0);
    public static double sideScatter = Math.toRadians(1.0);
    /** GUESS. How far off the robot's position usually is, inches, and its heading, radians. */
    public static double positionScatter = 1.0;
    public static double headingScatter = Math.toRadians(1.0);

    // ---------------------------------------------------------------- when to shoot
    /** GUESS. Seconds from "feed" to the ball leaving the wheels. */
    public static double feedDelay = 0.12;
    /** How long to average the robot's speeding up over, in seconds. Shorter reacts faster but shakes more. */
    public static double accelSmoothing = 0.06;
    /** How much to distrust a shot while the robot's speed is changing. 0 ignores it, 1 is cautious. */
    public static double accelDoubt = 0.5;
    /** Shoot when the chance of scoring is at least this (0 to 1). */
    public static double fireChance = 0.80;
    /** The quick-shoot button settles for this chance, because waiting costs time too. */
    public static double quickFireChance = 0.60;

    // ---------------------------------------------------------------- the shooter wheel
    /** GUESS. How far behind its orders the wheel runs, in seconds. Only matters while driving toward or away from the HIVE. */
    public static double wheelLag = 0.05;
    /**
     * How fast to add wheel speed while driving, in RPM per second. The motor can speed the wheel up in a blink, but it
     * can't slow it down. So if we chase every little swerve, the wheel ends up too fast and we wait for it. Standing
     * still, there's no limit. Set it to 100000 to turn this off.
     */
    public static double wheelRise = 400;
    /** MEASURED Dec 29 with "2 Shooter Tuner". How fast the wheel slows down by itself, in RPM per second. Settings.Shooter.COAST goes here if it isn't 0. */
    public static double wheelFall = 2261;
}
