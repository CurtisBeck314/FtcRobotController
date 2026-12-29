package org.firstinspires.ftc.teamcode.aim;

/**
 * Flies one pretend ball, a hundredth of a second at a time.
 *
 * Three things push on a ball in the air:
 *   gravity  pulls it down, always the same amount
 *   drag     pushes back against its motion, and grows with speed squared
 *            (these balls are light, hollow and full of holes, so drag matters)
 *   lift     pushes it upward across its path if it has backspin (about zero with two rollers)
 *
 * There is no neat formula once drag is included, so we take small steps:
 * look at the pushes, move a little, look again.
 */
public class BallFlight {
    /** Small enough to be right to a twentieth of an inch, big enough to be quick. */
    private static final double STEP = 0.01;
    private static final double LONGEST_FLIGHT = 2.0;

    // The ball right now: position (inches) and speed (inches per second).
    private double x, y, z, vx, vy, vz;
    // The pushes on it, filled in by findPushes().
    private double ax, ay, az;

    // What happened, read these after fly().
    /** True if the ball came through the (endless) plane of the opening from the outside. */
    public boolean crossed;
    /** Where it came through: inches right of the middle (field x) and inches up the face. */
    public double right, up;
    /** Seconds from leaving the wheels to coming through. */
    public double time;
    /** How fast it was falling as it came through, as an angle below level. */
    public double entryAngle;
    /** Its speed at that moment, field frame. */
    public double endVx, endVy, endVz;
    /**
     * How much room the ball needs from each edge. It's one ball radius when the ball comes in square. A ball that
     * comes in at a slant needs more, like a car turning into a narrow driveway. Close to the HIVE the ball is still
     * rising when it gets there, so it needs a lot of room at the bottom edge. From the side, it needs it at a side wall.
     */
    public double roomBottom, roomTop, roomLeft, roomRight;

    /** Flies a ball from this spot at this speed (field frame) and records where it meets the opening. */
    public boolean fly(double startX, double startY, double startZ,
                       double speedX, double speedY, double speedZ, Hive hive) {
        x = startX; y = startY; z = startZ;
        vx = speedX; vy = speedY; vz = speedZ;
        crossed = false;

        double before = hive.inFront(y, z);
        for (double t = 0; t < LONGEST_FLIGHT; t += STEP) {
            double oldX = x, oldY = y, oldZ = z;
            step(STEP);
            double after = hive.inFront(y, z);
            if (before > 0 && after <= 0) {
                // It came through during this step. Work out how far into the step it was.
                double part = before / (before - after);
                double cy = oldY + part * (y - oldY), cz = oldZ + part * (z - oldZ);
                right = oldX + part * (x - oldX) - hive.x;
                up = hive.upFace(cy, cz);
                time = t + part * STEP;
                entryAngle = Math.atan2(-vz, Math.hypot(vx, vy));
                endVx = vx; endVy = vy; endVz = vz;
                findRoom(hive);
                crossed = true;
                return true;
            }
            before = after;
            if (z < 0) return false;                       // hit the floor
        }
        return false;
    }

    private void findRoom(Hive hive) {
        double r = AimSettings.ballRadius;
        double into = Math.max(1e-6, -hive.speedOut(vy, vz)), upward = hive.speedUpFace(vy, vz);
        double slantUp = Math.min(10, Math.hypot(into, upward) / into), slantSide = Math.min(10, Math.hypot(into, vx) / into);
        roomBottom = upward > 0 ? r * slantUp : r;
        roomTop = upward < 0 ? r * slantUp : r;
        roomLeft = vx > 0 ? r * slantSide : r;
        roomRight = vx < 0 ? r * slantSide : r;
    }

    /** True if the ball went through the opening without touching an edge. Read it after fly(). */
    public boolean wentIn() {
        return crossed && right >= -Hive.HALF_WIDTH + roomLeft && right <= Hive.HALF_WIDTH - roomRight
                && up >= Hive.lowestUp(roomBottom) && up <= Hive.highestUp(right, roomTop);
    }

    /** One small step: guess the middle of the step, then use the pushes from the middle. */
    private void step(double dt) {
        findPushes(vx, vy, vz);
        double mx = vx + ax * dt / 2, my = vy + ay * dt / 2, mz = vz + az * dt / 2;
        findPushes(mx, my, mz);
        x += mx * dt; y += my * dt; z += mz * dt;
        vx += ax * dt; vy += ay * dt; vz += az * dt;
    }

    private void findPushes(double sx, double sy, double sz) {
        double level = Math.hypot(sx, sy);
        double speed = Math.sqrt(sx * sx + sy * sy + sz * sz);
        ax = -AimSettings.drag * speed * sx;
        ay = -AimSettings.drag * speed * sy;
        az = -AimSettings.drag * speed * sz - Hive.GRAVITY;
        if (AimSettings.lift != 0 && level > 1) {
            // Lift points across the path, on the upper side.
            double push = AimSettings.lift * speed;
            ax -= push * sz * sx / level;
            ay -= push * sz * sy / level;
            az += push * level;
        }
    }
}
