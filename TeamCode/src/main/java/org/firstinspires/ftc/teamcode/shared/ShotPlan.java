package org.firstinspires.ftc.teamcode.shared;

/**
 * The answer to "how do I shoot from here?" The aiming code fills this in every loop.
 * Like Snapshot, it's one object that gets reused.
 */
public final class ShotPlan {
    /** Where to point the turret, in radians. 0 is the robot's front, left is positive. */
    public double turretAngle;
    /** How fast that angle is changing, in radians per second, so the turret can keep up with a moving robot. */
    public double turretRate;
    /** How fast to spin the wheel, in RPM. */
    public double wheelRpm;
    /** Hood servo position, 0 to 1. Ignored if the robot has no hood. */
    public double hood;
    /** Inches from the turret to the middle of the opening, along the floor. */
    public double distance;
    /** True when we'd bet on this shot going in, if the wheel and turret are ready. */
    public boolean confident;
    /** The chance (0 to 1) that a ball fed right now goes in. Only the smart aim knows. NaN if we're using the simple one. */
    public double chance = Double.NaN;
    /** Why or why not, in plain words. */
    public String reason = "";
}
