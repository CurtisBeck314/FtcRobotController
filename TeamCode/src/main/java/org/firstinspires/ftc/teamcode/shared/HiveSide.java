package org.firstinspires.ftc.teamcode.shared;

/**
 * Which end of our HIVE is facing up. Only the end facing up can be scored in, and only
 * from that side of the field. Every tip flips it.
 * Red starts the match with AUDIENCE up. Blue starts with REAR up.
 */
public enum HiveSide {
    AUDIENCE, REAR;

    /** The side that will be up after the next tip. */
    public HiveSide other() {
        return this == AUDIENCE ? REAR : AUDIENCE;
    }

    /** The side that is up when a match starts. */
    public static HiveSide atMatchStart(Alliance alliance) {
        return alliance == Alliance.RED ? AUDIENCE : REAR;
    }
}
