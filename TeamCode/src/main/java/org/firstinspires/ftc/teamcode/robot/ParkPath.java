package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.shared.Alliance;
import org.firstinspires.ftc.teamcode.shared.Pose;

import java.util.ArrayList;
import java.util.List;

/**
 * The way to our loading zone from anywhere on the field, without driving into the hive.
 *
 * The hive's frame sits in the middle of the field, 49 inches wide and 39 deep. So we go around it:
 * across the field in front of it or behind it, then along the lane between the hive and our own wall.
 */
public final class ParkPath {
    /** Cross the field at least this far from the middle, so the corners of the robot clear the frame. */
    private static final double CROSS_AT = 38;

    private ParkPath() {
    }

    public static PathFollower from(Pose now, Alliance alliance) {
        boolean red = alliance == Alliance.RED;
        // Work it out as if we're red. If we're blue, turn the whole field around first and back again at the end.
        Pose here = red ? now : now.halfTurn();
        double lane = Settings.Auto.LANE_X;
        List<Pose> spots = new ArrayList<>();

        boolean inLane = here.x < lane + 6;
        boolean farSide = here.y > 0;       // the park spot is on this side too
        double crossAt = farSide ? Math.max(CROSS_AT, here.y - 15) : Math.min(-CROSS_AT, here.y + 15);
        // Right beside the hive, or close in front of it? Back away from it first.
        if (!inLane && Math.abs(here.y) < CROSS_AT) spots.add(Pose.degrees(here.x, crossAt, Settings.Field.PARK_DEGREES));
        // Flat on a wall? Pull straight out before turning, because there might be a flower next to us.
        if (!inLane && Math.abs(here.y) > 52) spots.add(new Pose(here.x, crossAt, here.heading));
        if (!inLane) spots.add(Pose.degrees(lane, crossAt, Settings.Field.PARK_DEGREES));
        if (!farSide) spots.add(Pose.degrees(lane, 20, Settings.Field.PARK_DEGREES));
        spots.add(Pose.degrees(Settings.Field.PARK_X, Settings.Field.PARK_Y, Settings.Field.PARK_DEGREES));

        Pose[] path = new Pose[spots.size()];
        for (int i = 0; i < path.length; i++) path[i] = red ? spots.get(i) : spots.get(i).halfTurn();
        return new PathFollower(path);
    }
}
