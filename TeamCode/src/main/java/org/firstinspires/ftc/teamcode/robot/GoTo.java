package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.shared.Motion;
import org.firstinspires.ftc.teamcode.shared.Pose;

/**
 * Drives to a spot, or holds one. Holding still is just "go to where I already am".
 *
 * Far away, it goes as fast as it can and still stop in time. A car braking from speed v needs
 * v*v / (2 * braking) of road, so the fastest safe speed with d inches left is
 * sqrt(2 * braking * d). Close in, the speed is just PULL times the distance, so it settles
 * gently instead of slamming back and forth.
 */
public final class GoTo {
    private GoTo() {
    }

    public static Motion spot(Pose target, Pose now, Motion moving, double topSpeed) {
        return passing(target, 0, now, moving, topSpeed);
    }

    /**
     * Same thing, but for a point in the middle of a path. roadAfter is how many more inches there
     * are after this point, so it doesn't slow down for a corner like it's the end.
     */
    public static Motion passing(Pose target, double roadAfter, Pose now, Motion moving, double topSpeed) {
        double dx = target.x - now.x;
        double dy = target.y - now.y;
        double distance = Math.hypot(dx, dy);
        double speed = Math.min(topSpeed, safeSpeed(distance + roadAfter, Settings.Drive.PULL, Settings.Drive.BRAKING));
        double vx = distance > 0.01 ? dx / distance * speed : 0;
        double vy = distance > 0.01 ? dy / distance * speed : 0;

        double angleOff = Pose.wrap(target.heading - now.heading);
        double turn = Math.min(Settings.Drive.AUTO_TURN_SPEED,
                safeSpeed(Math.abs(angleOff), Settings.Drive.TURN_PULL, Settings.Drive.TURN_BRAKING));
        turn *= Math.signum(angleOff);

        // If we're going slower or faster than planned, push back a little. This also fights bumps.
        double fix = 0.4;
        return new Motion(vx + fix * (vx - moving.vx), vy + fix * (vy - moving.vy), turn + fix * (turn - moving.turn));
    }

    private static double safeSpeed(double left, double pull, double braking) {
        return Math.min(pull * left, Math.sqrt(2 * braking * left));
    }

    public static boolean isThere(Pose target, Pose now, Motion moving) {
        return target.distanceTo(now) < Settings.Drive.THERE_INCHES
                && Math.abs(Pose.wrap(target.heading - now.heading)) < Math.toRadians(Settings.Drive.THERE_DEGREES)
                && moving.speed() < 6;
    }
}
