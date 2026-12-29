package org.firstinspires.ftc.teamcode.telemetry;

import org.firstinspires.ftc.teamcode.shared.Snapshot;

/**
 * The list of everything we record. One line here = one column in the log file and one
 * number on the live page.
 *
 * TO RECORD SOMETHING NEW: add it to Snapshot, fill it in where the robot reads its sensors,
 * then add one line below. Nothing else needs to change.
 *
 * How to read a line:   number("rpm", 1, s -> s.wheelRpm)
 *   "rpm"            the column name. The end of the name says the unit: _s seconds, _ms
 *                    milliseconds, _in inches, _ips inches per second, _deg degrees, _dps
 *                    degrees per second, _a amps, _v volts.
 *   1                how many digits to keep after the decimal point
 *   s -> s.wheelRpm  where the number comes from in the Snapshot
 */
final class Columns {

    static final NumberColumn[] NUMBERS = {
            // Time
            number("t_s", 4, s -> s.time),
            number("loop_ms", 2, s -> s.loopMs),

            // Where the robot is (inches, middle of the field is 0,0) and how fast it is moving
            number("x_in", 2, s -> s.pose.x),
            number("y_in", 2, s -> s.pose.y),
            number("heading_deg", 2, s -> Math.toDegrees(s.pose.heading)),
            number("vx_ips", 1, s -> s.motion.vx),
            number("vy_ips", 1, s -> s.motion.vy),
            number("turn_dps", 1, s -> Math.toDegrees(s.motion.turn)),
            number("pose_good", 0, s -> yesNo(s.poseGood)),

            // Shooter
            number("rpm_target", 0, s -> s.wheelTargetRpm),
            number("rpm", 1, s -> s.wheelRpm),
            number("rpm_raw", 1, s -> s.wheelRawRpm),
            number("shooter_power", 3, s -> s.shooterPower),
            number("shooter_a", 2, s -> s.shooterAmps),
            number("wheel_ready", 0, s -> yesNo(s.wheelReady)),

            // Turret and hood
            number("turret_target_deg", 2, s -> Math.toDegrees(s.turretTarget)),
            number("turret_deg", 2, s -> Math.toDegrees(s.turretAngle)),
            number("turret_dps", 1, s -> Math.toDegrees(s.turretRate)),
            number("turret_ready", 0, s -> yesNo(s.turretReady)),
            number("hood", 3, s -> s.hoodTarget),

            // Intake and transfer
            number("intake_power", 2, s -> s.intakePower),
            number("intake_speed", 1, s -> s.intakeSpeed),
            number("intake_a", 2, s -> s.intakeAmps),
            number("transfer_power", 2, s -> s.transferPower),
            number("transfer_speed", 1, s -> s.transferSpeed),
            number("transfer_a", 2, s -> s.transferAmps),
            number("trigger_open", 0, s -> yesNo(s.triggerOpen)),

            // Counting. shot_count goes up by one each time a ball leaves.
            number("balls_on_board", 0, s -> s.ballsOnBoard),
            number("balls_in", 0, s -> s.ballsTakenIn),
            number("shot_count", 0, s -> s.shotsCounted),
            number("last_shot_s", 4, s -> s.lastShotTime),

            // Battery
            number("battery_v", 2, s -> s.batteryVolts),
    };

    /** Same idea, for words. */
    static final WordColumn[] WORDS = {
            word("alliance", s -> String.valueOf(s.alliance)),
            word("hive_up", s -> String.valueOf(s.hiveUp)),
            word("mode", s -> s.mode),
            word("note", s -> s.note),
    };

    // ---------------------------------------------------------------------------------------
    // You shouldn't need to change anything below here.
    // ---------------------------------------------------------------------------------------

    interface FromSnapshot {
        double get(Snapshot s);
    }

    interface WordFromSnapshot {
        String get(Snapshot s);
    }

    static final class NumberColumn {
        final String name;
        final int digits;
        final FromSnapshot from;

        NumberColumn(String name, int digits, FromSnapshot from) {
            this.name = name;
            this.digits = digits;
            this.from = from;
        }
    }

    static final class WordColumn {
        final String name;
        final WordFromSnapshot from;

        WordColumn(String name, WordFromSnapshot from) {
            this.name = name;
            this.from = from;
        }
    }

    private static NumberColumn number(String name, int digits, FromSnapshot from) {
        return new NumberColumn(name, digits, from);
    }

    private static WordColumn word(String name, WordFromSnapshot from) {
        return new WordColumn(name, from);
    }

    private static double yesNo(boolean value) {
        return value ? 1 : 0;
    }

    /** Where a number column sits, or -1 if there isn't one with that name. */
    static int indexOf(String name) {
        for (int i = 0; i < NUMBERS.length; i++) {
            if (NUMBERS[i].name.equals(name)) return i;
        }
        return -1;
    }

    private Columns() {}
}
