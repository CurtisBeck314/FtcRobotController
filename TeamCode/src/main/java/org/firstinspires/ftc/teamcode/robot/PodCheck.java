package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.shared.Motion;
import org.firstinspires.ftc.teamcode.shared.Snapshot;

/**
 * Makes sure both pods count, the first time autonomous drives each way.
 *
 * The Pinpoint can tell when a pod is unplugged, but not when it's stuck or off the floor. Then the position
 * just stands still, and a robot driving itself would go on and on, right into the hive. So if we ask for speed one
 * way and that pod has never seen any, stop.
 */
public final class PodCheck {
    /** A working pod shows it in about a tenth of a second. */
    private static final double LONG_ENOUGH = 0.3;

    private final ElapsedTime sinceFine = new ElapsedTime();
    private boolean wasFine = true;
    private boolean forwardWorks;
    private boolean sidewaysWorks;

    /** Call every loop. Returns true if a pod doesn't count. */
    public boolean isPodDead(Motion wanted, Snapshot now) {
        double cos = Math.cos(now.pose.heading);
        double sin = Math.sin(now.pose.heading);
        // Asking for this many inches per second has to show. It's 20, or less if AUTO_SPEED is turned way down.
        double asking = Math.min(20, 0.7 * Settings.Drive.AUTO_SPEED);
        double moving = 0.4 * asking;
        // While turning fast, a pod that isn't in the middle of the robot moves anyway, so that doesn't prove anything.
        boolean turning = Math.abs(now.motion.turn) > asking / 20;
        if (!turning && Math.abs(now.motion.vx * cos + now.motion.vy * sin) > moving) forwardWorks = true;
        if (!turning && Math.abs(now.motion.vy * cos - now.motion.vx * sin) > moving) sidewaysWorks = true;

        boolean fine = wanted == null || !now.poseGood || turning
                || ((forwardWorks || Math.abs(wanted.vx * cos + wanted.vy * sin) < asking)
                && (sidewaysWorks || Math.abs(wanted.vy * cos - wanted.vx * sin) < asking));
        if (fine || wasFine) sinceFine.reset();
        wasFine = fine;
        return sinceFine.seconds() > LONG_ENOUGH;
    }
}
