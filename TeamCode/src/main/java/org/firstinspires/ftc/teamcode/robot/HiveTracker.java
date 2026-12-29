package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.shared.Alliance;
import org.firstinspires.ftc.teamcode.shared.HiveSide;
import org.firstinspires.ftc.teamcode.shared.Pose;

/**
 * Which end of our hive is up, and about how much is in it.
 *
 * It can only count our own shots, not our partner's, and not which ones missed. So in
 * autonomous it's used to know when the first tip should happen, and in TeleOp the driver
 * says which end is up with the D-pad.
 */
public final class HiveTracker {
    private Alliance alliance = Alliance.RED;
    private HiveSide up = HiveSide.AUDIENCE;
    private double weight;          // in yellow balls

    /** Matches start with three nectar already in the raised end. */
    public void startMatch(Alliance newAlliance) {
        alliance = newAlliance;
        up = HiveSide.atMatchStart(alliance);
        weight = 3 * Settings.Field.NECTAR_WORTH;
    }

    public void carryOn(Alliance newAlliance, HiveSide newUp, double newWeight) {
        alliance = newAlliance;
        up = newUp;
        weight = newWeight;
    }

    /** Call when a ball is shot. Returns true if this is the one that should tip it. */
    public boolean addShot() {
        double enough = Settings.Field.BALLS_TO_TIP - 0.06;
        boolean before = weight >= enough;
        weight += 1;
        return !before && weight >= enough;
    }

    /** It tipped (or the driver says so). The other end is up now, and it's empty. */
    public void setUp(HiveSide newUp) {
        if (newUp != up) weight = 0;
        up = newUp;
    }

    public HiveSide getUp() {
        return up;
    }

    public double getWeight() {
        return weight;
    }

    /** The middle of the raised opening, seen from above. */
    public static Pose opening(Alliance alliance, HiveSide up) {
        double x = alliance == Alliance.RED ? Settings.Field.HIVE_X : -Settings.Field.HIVE_X;
        double y = up == HiveSide.AUDIENCE ? -Settings.Field.OPENING_Y : Settings.Field.OPENING_Y;
        return new Pose(x, y, 0);
    }
}
