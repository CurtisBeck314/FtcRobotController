package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.shared.Motion;
import org.firstinspires.ftc.teamcode.shared.Pose;

/**
 * Follows a list of spots, like connect the dots. It cuts each corner a little instead of
 * stopping at it.
 */
public final class PathFollower {
    /** Close enough to a middle dot to start heading for the next one. */
    private static final double CORNER_INCHES = 7;

    private final Pose[] spots;
    private int going;      // which spot we're driving to now

    public PathFollower(Pose... spots) {
        this.spots = spots;
    }

    public Motion next(Pose now, Motion moving, double topSpeed) {
        while (going < spots.length - 1 && now.distanceTo(spots[going]) < CORNER_INCHES) going++;
        double roadAfter = 0;
        for (int i = going; i < spots.length - 1; i++) roadAfter += spots[i].distanceTo(spots[i + 1]);
        return GoTo.passing(spots[going], roadAfter, now, moving, topSpeed);
    }

    public boolean isDone(Pose now, Motion moving) {
        return going == spots.length - 1 && GoTo.isThere(spots[going], now, moving);
    }
}
