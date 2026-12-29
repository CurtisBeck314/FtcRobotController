package org.firstinspires.ftc.teamcode.aim;

/** What the aimer says to do. One of these comes back from Aimer.solve() every loop. */
public class AimResult {
    /** False when there is no shot from here. "why" says the reason. The other numbers are then the last good ones. */
    public boolean possible;

    /** Point the turret here (radians from the robot's front, left is +), turning this fast. */
    public double turretAngle, turretRate;
    /**
     * 0 when the turret can reach. Otherwise the turret is out of travel, and the robot itself must turn this much
     * (radians, left is +) before the shot is possible.
     */
    public double turnRobot;
    /** Spin the wheel this fast. */
    public double wheelRpm;
    /** The slowest and fastest wheel speeds that still go in from here. */
    public double wheelRpmLow, wheelRpmHigh;
    /** Upward launch angle, for a robot with a moving hood. */
    public double launchAngle;
    /** Seconds the ball will be in the air, and level inches from the shooter to the aim point. */
    public double flightTime, distance;

    /** If a ball were fed right now: the chance it goes in, 0 to 1. */
    public double chance;
    /** ...and where it would come through the opening, inches right of the middle and up from the bottom edge. */
    public double missRight, missUp;
    /** Feed a ball now, yes or no. */
    public boolean fire;
    /** The reason, in plain words. */
    public String why = "starting up";
}
