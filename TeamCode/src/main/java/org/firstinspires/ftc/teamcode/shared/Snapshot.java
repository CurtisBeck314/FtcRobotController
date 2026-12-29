package org.firstinspires.ftc.teamcode.shared;

/**
 * Everything the robot knows right now, in one place. The Robot fills this in once per loop.
 * The aiming code reads it, and the live data code sends it to a laptop.
 *
 * It is one object that gets reused every loop (making thousands of new objects slows the robot
 * down), so copy out any number you want to keep.
 */
public final class Snapshot {
    // --- Time ---
    /** Seconds since the program started. Never goes backwards. */
    public double time;
    /** How long the last loop took, in milliseconds. Under 15 is good. */
    public double loopMs;

    // --- Match ---
    public Alliance alliance = Alliance.RED;
    public HiveSide hiveUp = HiveSide.AUDIENCE;
    /** What the robot is doing, in words, such as "QUICK" or "HOLD". */
    public String mode = "";
    /** Why it is or isn't shooting right now, in plain words. */
    public String note = "";

    // --- Position ---
    public Pose pose = new Pose(0, 0, 0);
    public Motion motion = Motion.STOPPED;
    /** False if the position can't be trusted (sensor missing, unplugged or reporting a fault). */
    public boolean poseGood;

    // --- Shooter: wheel speed in turns per minute (RPM) of the wheel itself ---
    public double wheelTargetRpm;
    public double wheelRpm;
    public double wheelRawRpm;
    public double shooterPower;
    public boolean wheelReady;

    // --- Turret: radians, 0 is the robot's front, positive is to the left ---
    public double turretTarget;
    public double turretAngle;
    public double turretRate;
    public boolean turretReady;
    public double hoodTarget;

    // --- Intake and transfer ---
    public double intakePower;
    public double intakeSpeed;
    public double transferPower;
    public double transferSpeed;
    /** The servo gate between the transfer and the wheel had time to open. */
    public boolean triggerOpen;
    public double intakeAmps;
    public double transferAmps;
    public double shooterAmps;

    // --- Counting ---
    public int ballsOnBoard;
    /** Totals since the program started. They only go up. When shotsCounted goes up, a ball just left. */
    public int ballsTakenIn;
    public int shotsCounted;
    /** The time (same clock as "time") that the last shot was noticed. */
    public double lastShotTime;

    // --- Power ---
    public double batteryVolts = 12;
}
