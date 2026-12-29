package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.shared.HiveSide;
import org.firstinspires.ftc.teamcode.shared.Pose;
import org.firstinspires.ftc.teamcode.shared.ShotPlan;
import org.firstinspires.ftc.teamcode.shared.Snapshot;

/**
 * The simple way to aim: point at the opening, and look up the wheel speed for this distance in
 * a table. The aim folder has a smarter way. This one is the backup, and it's easier to follow.
 *
 * If the robot is moving, the ball keeps the robot's speed when it leaves. So we aim at a spot
 * that's shifted back by (robot speed * time in the air), and the two cancel out.
 */
public final class SimpleAim {
    /** About how long a ball is in the air. */
    private static final double SECONDS_IN_AIR = 0.4;
    /** Half the depth of the hive frame, in inches. */
    private static final double HIVE_EDGE = 19.5;

    public void solve(Snapshot now, ShotPlan plan) {
        Pose robot = now.pose;
        Pose opening = HiveTracker.opening(now.alliance, now.hiveUp);

        // The turret might not be in the middle of the robot.
        double cos = Math.cos(robot.heading);
        double sin = Math.sin(robot.heading);
        double turretX = robot.x + Settings.Turret.FORWARD_INCHES * cos - Settings.Turret.LEFT_INCHES * sin;
        double turretY = robot.y + Settings.Turret.FORWARD_INCHES * sin + Settings.Turret.LEFT_INCHES * cos;

        double dx = opening.x - now.motion.vx * SECONDS_IN_AIR - turretX;
        double dy = opening.y - now.motion.vy * SECONDS_IN_AIR - turretY;
        double distance = Math.hypot(dx, dy);

        plan.distance = distance;
        plan.turretAngle = Pose.wrap(Math.atan2(dy, dx) - robot.heading + Math.toRadians(Settings.Turret.TRIM_DEGREES));
        // The robot turning left makes the target swing right, so the turret has to turn the other way.
        double swing = (dy * now.motion.vx - dx * now.motion.vy) / Math.max(100, distance * distance);
        plan.turretRate = swing - now.motion.turn;
        plan.wheelRpm = lookUp(distance, 1) * (1 + Settings.Shooter.SPEED_TRIM);
        plan.hood = lookUp(distance, 2);

        double[][] table = Settings.Shooter.DISTANCE_TABLE;
        double side = sideDegrees(turretX, turretY, opening, now.hiveUp);
        plan.confident = false;
        if (side > 90) plan.reason = "Wrong side of the hive";
        else if (side > Settings.Field.SHOOT_MAX_SIDE_DEGREES + 15) plan.reason = "Too far off to the side";
        else if (distance < table[0][0]) plan.reason = "Too close";
        else if (distance > table[table.length - 1][0]) plan.reason = "Too far";
        else if (now.motion.speed() > 40 || Math.abs(now.motion.turn) > 2.5) plan.reason = "Moving too fast";
        else {
            plan.confident = true;
            plan.reason = "Good shot";
        }
    }

    /** How far off to the side of the opening this spot is. 0 is straight out in front. */
    static double sideDegrees(double x, double y, Pose opening, HiveSide up) {
        double outward = up == HiveSide.AUDIENCE ? opening.y - y : y - opening.y;
        return Math.toDegrees(Math.abs(Math.atan2(x - opening.x, outward)));
    }

    /** Reads the distance table, and draws a straight line between the two closest rows. */
    static double lookUp(double distance, int column) {
        double[][] table = Settings.Shooter.DISTANCE_TABLE;
        if (distance <= table[0][0]) return table[0][column];
        for (int i = 1; i < table.length; i++) {
            if (distance <= table[i][0]) {
                double part = (distance - table[i - 1][0]) / (table[i][0] - table[i - 1][0]);
                return table[i - 1][column] + part * (table[i][column] - table[i - 1][column]);
            }
        }
        return table[table.length - 1][column];
    }

    /**
     * The same spot, but far enough from the walls to turn. A turned robot takes up more room, and when it leans on a
     * wall, the wall holds it a few degrees off.
     */
    public static Pose roomToTurn(Pose spot) {
        double wall = 70.5;
        double halfRobot = wall - Math.abs(Settings.Position.RESET_X);      // it's flat on the wall there
        double room = halfRobot * (Math.abs(Math.cos(spot.heading)) + Math.abs(Math.sin(spot.heading)));
        double most = wall - 0.5 - room;
        return new Pose(Math.max(-most, Math.min(most, spot.x)), Math.max(-most, Math.min(most, spot.y)), spot.heading);
    }

    /**
     * The closest good place to shoot from. "Good" is a slice of the floor in front of the
     * opening: not too close, not too far, not too far off to the side. If we're already in it,
     * the answer is right here.
     */
    public static Pose closestGoodSpot(Snapshot now) {
        Pose opening = HiveTracker.opening(now.alliance, now.hiveUp);
        double outwardSign = now.hiveUp == HiveSide.AUDIENCE ? -1 : 1;
        double outward = (now.pose.y - opening.y) * outwardSign;
        double sideways = now.pose.x - opening.x;

        double most = Math.toRadians(Settings.Field.SHOOT_MAX_SIDE_DEGREES);
        double side = Math.max(-most, Math.min(most, Math.atan2(sideways, outward)));
        double distance = Math.max(Settings.Field.SHOOT_MIN_INCHES,
                Math.min(Settings.Field.SHOOT_MAX_INCHES, Math.hypot(sideways, outward)));

        // Don't ask for a spot inside a wall. The robot is about 9 inches from middle to edge.
        double x = Math.max(-61, Math.min(61, opening.x + distance * Math.sin(side)));
        double y = Math.max(-61, Math.min(61, opening.y + outwardSign * distance * Math.cos(side)));
        return new Pose(x, y, now.pose.heading);
    }

    /** True if we're on the same side of the hive as the raised opening. */
    public static boolean isOnGoodSide(Snapshot now) {
        return now.hiveUp == HiveSide.AUDIENCE ? now.pose.y < -HIVE_EDGE : now.pose.y > HIVE_EDGE;
    }

    /** True if we're clearly on the side of the opening that's down. (Beside the hive isn't either side.) */
    public static boolean isOnOtherSide(Snapshot now) {
        return now.hiveUp == HiveSide.AUDIENCE ? now.pose.y > HIVE_EDGE : now.pose.y < -HIVE_EDGE;
    }
}
