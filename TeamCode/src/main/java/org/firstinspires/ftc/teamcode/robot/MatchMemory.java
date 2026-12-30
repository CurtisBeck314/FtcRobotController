package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.shared.Alliance;
import org.firstinspires.ftc.teamcode.shared.HiveSide;
import org.firstinspires.ftc.teamcode.shared.Pose;

/**
 * What one program passes on to the next one. Autonomous passes it to TeleOp. If TeleOp gets
 * stopped in the middle of a match and started again, it passes it to itself.
 *
 * "static" means these belong to the app, not to one program, so they're still here when the next
 * program starts. They only go away if the robot is turned off or new code is downloaded.
 */
public final class MatchMemory {
    /** When this was saved. 0 means nothing has been saved since the robot was turned on. */
    public static long savedAtMillis = 0;
    /** True if autonomous was the last one to save. */
    public static boolean fromAuto = false;
    public static Alliance alliance = Alliance.RED;
    public static Pose pose = new Pose(0, 0, 0);
    public static boolean poseGood = false;
    public static String whyLost = "";              // for the Driver Station, when poseGood is false
    public static int ballsOnBoard;
    public static HiveSide hiveUp = HiveSide.AUDIENCE;
    public static double hiveWeight;

    /** What the turret's encoder reads when it faces the front. NaN if nobody has said yet. */
    public static double turretFrontTicks = Double.NaN;
    /** What the turret's encoder read last. If it's suddenly 0, the hub restarted and forgot. */
    public static double turretLastTicks = 0;
    /** True if it stopped seeing the turret move, or the encoder started over at 0. Either way, the front might be wrong now. */
    public static boolean turretBroke = false;
    /** Where the servo last had the turret, in degrees from the front. NaN if nobody knows. */
    public static double turretDegrees = Double.NaN;
    /** How far off that can be, in degrees. It's more if the program ended while the turret was turning, because then it rolls on. */
    public static double turretMayBeOff = 15;
    /** When that was. If it's a while ago, somebody could have turned the turret by hand since then. */
    public static long turretSeenMillis = 0;

    private MatchMemory() {
    }

    /** Old news is worse than no news. Ten minutes later it's a different match. */
    public static boolean isFresh() {
        return savedAtMillis != 0 && System.currentTimeMillis() - savedAtMillis < 10 * 60 * 1000;
    }

    /** Forget everything, as if the robot was just turned on. */
    public static void forget() {
        savedAtMillis = 0;
        fromAuto = false;
        turretFrontTicks = Double.NaN;
        turretLastTicks = 0;
        turretBroke = false;
        turretDegrees = Double.NaN;
        turretMayBeOff = 15;
        turretSeenMillis = 0;
    }
}
