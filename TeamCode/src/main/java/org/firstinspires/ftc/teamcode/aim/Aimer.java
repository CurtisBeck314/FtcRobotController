package org.firstinspires.ftc.teamcode.aim;

import org.firstinspires.ftc.teamcode.shared.Motion;
import org.firstinspires.ftc.teamcode.shared.Pose;
import org.firstinspires.ftc.teamcode.shared.Snapshot;

/**
 * Works out where to point the turret, how fast to spin the wheel, and whether to shoot right now.
 *
 * The idea is the same as sighting in by hand:
 *   1. Look up the wheel speed for this distance (ShotTable) and point at the opening.
 *   2. Fly a pretend ball with those settings, including the push it gets from the robot moving.
 *   3. See how far it missed, correct, and fly another one.
 * Each loop starts from last loop's answer, so one or two corrections are plenty.
 *
 * Then it flies one more ball using what the robot is REALLY doing (the turret's actual angle and the
 * wheel's actual speed) to get the chance that a ball fed right now goes in.
 *
 * With a by-hand table there is no physics to fly, so it uses the simple rule instead:
 * aim beside the target by (robot speed x time in the air).
 */
public class Aimer {

    /** The ways of allowing for the robot's motion. The simulator compares them (see RESULTS.md in the project files, folder aim). */
    public enum MotionRule { IGNORE, SPEED_TIMES_TIME, TEST_FLY }

    public MotionRule motionRule = MotionRule.TEST_FLY;

    /**
     * The driver's fine tuning, like the knobs on a rifle scope. If every shot lands a bit right, add some turret trim.
     * trimTurret is radians (left is +). trimSpeed is a fraction: 0.01 is one percent faster. Both start at zero.
     */
    public double trimTurret = 0, trimSpeed = 0;

    private ShotTable table;
    private final BallFlight ball = new BallFlight();
    private final AimResult result = new AimResult();

    // Last loop's answer, to start from: which way the ball should leave (field direction) and at what RPM.
    private boolean haveLast = false;
    private double direction, rpm;
    private double lastSide, lastTargetX;
    private double lastTurret, lastTurretTime = -1;
    private double lastRpm, rpmRate, lastRpmTime = -1, lastOrder, lastOrderTime = -1;

    // How fast the direction to shoot in is swinging around as we drive past, over the field (radians per second).
    private double swing;

    // How quickly the robot is speeding up or slowing down, in field directions (inches per second, per second).
    private double accelX, accelY, lastVx, lastVy, lastMotionTime = -1;

    /** How the crossing point moves when we nudge each setting. Filled in by learnNudges(). */
    private double rightPerRad, upPerRad, rightPerRpm, upPerRpm, upPerAngle, rightPerAngle;

    public Aimer(ShotTable table) {
        this.table = table;
    }

    public Aimer() {
        this(ShotTable.fromPhysics());
    }

    /** Call after changing the ball or shooter numbers in AimSettings. Takes a moment, so not while driving. */
    public void rebuild() {
        table = ShotTable.fromPhysics();
        haveLast = false;
    }

    public void useTable(ShotTable newTable) {
        table = newTable;
        haveLast = false;
    }

    public ShotTable table() {
        return table;
    }

    // ================================================================== the main job, once per loop

    /** Uses the wheel speed the robot reports now. */
    public AimResult solve(Snapshot now) {
        return solve(now, now.wheelRpm);
    }

    /** Same, but with a better guess of the wheel speed when the next ball reaches it. */
    public AimResult solve(Snapshot now, double wheelRpmAtRelease) {
        Hive hive = new Hive(now.alliance, now.hiveUp);
        result.possible = false;
        result.fire = false;
        result.chance = 0;
        result.turnRobot = 0;

        if (!now.poseGood) return no("position is not trusted, use a preset shot");
        // One missing number would spoil every answer after it, so skip this loop.
        double all = now.pose.x + now.pose.y + now.pose.heading + now.motion.vx + now.motion.vy + now.motion.turn;
        if (Double.isNaN(all) || Double.isInfinite(all)) return no("position reading is broken");
        if (!hive.facing(now.pose.y)) return no("wrong half of the field for the cell that is up");

        // Everything is worked out for the moment the ball leaves, a feed delay from now.
        watchSpeedingUp(now);
        Launch launch = new Launch(now.pose, now.motion, AimSettings.feedDelay);

        // Start from last time if it was the same target, otherwise from the table.
        if (!haveLast || hive.side != lastSide || hive.x != lastTargetX) {
            firstGuess(launch, hive);
        }
        lastSide = hive.side;
        lastTargetX = hive.x;

        launch.leaveToward(direction);
        double distance = launch.distanceToAim(hive);
        result.distance = distance;
        if (table.isEmpty()) return no("the shot table is empty");
        if (distance < table.nearest()) return no("too close");
        if (distance > table.farthest()) return no("too far");
        ShotTable.Row row = table.at(distance);

        boolean flown = table.physics && motionRule == MotionRule.TEST_FLY && refine(launch, hive);
        if (!flown) simpleRule(launch, hive);

        rpm = clamp(rpm, AimSettings.wheelMinRpm, AimSettings.wheelMaxRpm);
        haveLast = true;
        result.possible = true;
        swing = swingOf(launch, hive, flown ? result.flightTime : row.time);
        double trimmed = 1 + trimSpeed;
        result.wheelRpm = wheelOrder(now) * trimmed;
        result.wheelRpmLow = trimmed * rpm * row.rpmLow / row.rpm;
        result.wheelRpmHigh = trimmed * rpm * row.rpmHigh / row.rpm;
        result.launchAngle = row.launchAngle;
        if (!flown) result.flightTime = row.time;

        boolean reachable = turretOrder(launch, now);
        // While we drive, the wheel order keeps moving until the ball leaves, and the wheel moves with it.
        double stillToCome = clamp(rpmRate, -AimSettings.wheelFall, AimSettings.wheelRise) * (AimSettings.feedDelay - AimSettings.wheelLag);
        judge(launch, hive, now, wheelRpmAtRelease / trimmed + stillToCome, reachable);
        return result;
    }

    /**
     * Works out how fast our speed is changing. While the driver swerves, or someone hits us, the speed the ball
     * gets is hard to know ahead of time, so the chance goes down and the robot waits a moment.
     * (We tried predicting the new speed instead. In the simulator that did not help. Waiting did.)
     */
    private void watchSpeedingUp(Snapshot now) {
        double dt = now.time - lastMotionTime;
        if (lastMotionTime >= 0 && dt > 0.001 && dt < 0.2) {
            double part = Math.min(1, dt / AimSettings.accelSmoothing);
            accelX += part * ((now.motion.vx - lastVx) / dt - accelX);
            accelY += part * ((now.motion.vy - lastVy) / dt - accelY);
        } else {
            accelX = accelY = 0;
        }
        lastVx = now.motion.vx;
        lastVy = now.motion.vy;
        lastMotionTime = now.time;
    }

    /** Drive past the HIVE and the direction to it swings around, faster when we're closer. */
    private double swingOf(Launch launch, Hive hive, double airTime) {
        double dx = hive.x - launch.vx * airTime - launch.x, dy = hive.yAt(AimSettings.aimUp) - launch.vy * airTime - launch.y;
        return (launch.vx * Math.sin(direction) - launch.vy * Math.cos(direction)) / Math.max(12, Math.hypot(dx, dy));
    }

    // ================================================================== finding the aim

    private void firstGuess(Launch launch, Hive hive) {
        direction = launch.directionTo(hive.x, hive.yAt(AimSettings.aimUp));
        simpleRule(launch, hive);
    }

    /** Aim beside the target by (robot speed x time in the air). With IGNORE, aim straight at it. */
    private void simpleRule(Launch launch, Hive hive) {
        if (table.isEmpty()) return;
        double targetX = hive.x, targetY = hive.yAt(AimSettings.aimUp);
        double aimX = targetX, aimY = targetY;
        for (int i = 0; i < 4; i++) {
            direction = launch.directionTo(aimX, aimY);
            launch.leaveToward(direction);
            double distance = Math.hypot(aimX - launch.x, aimY - launch.y);
            ShotTable.Row row = table.at(distance);
            rpm = row.rpm;
            if (motionRule == MotionRule.IGNORE) return;
            aimX = targetX - launch.vx * row.time;
            aimY = targetY - launch.vy * row.time;
        }
    }

    /** Fly, see the miss, correct. Returns false if the pretend ball never reached the opening. */
    private boolean refine(Launch launch, Hive hive) {
        for (int i = 0; i < 3; i++) {
            if (!launch.fly(ball, hive, direction, rpm, 0)) {
                firstGuess(launch, hive);
                if (!launch.fly(ball, hive, direction, rpm, 0)) return false;
            }
            double right = ball.right, up = ball.up;
            result.flightTime = ball.time;
            boolean close = Math.abs(right) < 0.05 && Math.abs(up - AimSettings.aimUp) < 0.05;
            if (close && i > 0) return true;
            if (!learnNudges(launch, hive, right, up)) return false;

            // Two misses (sideways and up) and two knobs (direction and wheel speed): solve for both nudges.
            double missRight = right, missUp = up - AimSettings.aimUp;
            double both = rightPerRad * upPerRpm - rightPerRpm * upPerRad;
            if (Math.abs(both) < 1e-9) return false;
            double turn = (missRight * upPerRpm - rightPerRpm * missUp) / both;
            double spin = (rightPerRad * missUp - upPerRad * missRight) / both;
            direction -= clamp(turn, -0.3, 0.3);
            rpm = clamp(rpm - clamp(spin, -400, 400), AimSettings.wheelMinRpm, AimSettings.wheelMaxRpm);
        }
        return launch.fly(ball, hive, direction, rpm, 0)
                && Math.abs(ball.right) < 1 && Math.abs(ball.up - AimSettings.aimUp) < 1;
    }

    /** Change one thing at a time by a little and see how far the crossing point moves. */
    private boolean learnNudges(Launch launch, Hive hive, double right, double up) {
        double turn = 0.01, spin = 20, tilt = 0.01;
        if (!launch.fly(ball, hive, direction + turn, rpm, 0)) return false;
        rightPerRad = (ball.right - right) / turn;
        upPerRad = (ball.up - up) / turn;
        if (!launch.fly(ball, hive, direction, rpm + spin, 0)) return false;
        rightPerRpm = (ball.right - right) / spin;
        upPerRpm = (ball.up - up) / spin;
        if (!launch.fly(ball, hive, direction, rpm, tilt)) return false;
        rightPerAngle = (ball.right - right) / tilt;
        upPerAngle = (ball.up - up) / tilt;
        return true;
    }

    // ================================================================== turning the aim into orders

    /** Turns the field direction into a turret angle, ahead of time by the turret's lag. False if out of reach. */
    private boolean turretOrder(Launch launch, Snapshot now) {
        double wanted = direction - AimSettings.launchSide + trimTurret - launch.heading;     // at the moment the ball leaves
        if (AimSettings.turretMax - AimSettings.turretMin < 0.001) return robotOrder(wanted, now);
        wanted = nearestTurn(wanted, now.turretAngle);

        // How fast that answer is moving, from the last loop to this one (smoothed).
        double dt = now.time - lastTurretTime;
        double rate = -now.motion.turn;                                          // cancels the robot's own turning
        if (lastTurretTime >= 0 && dt > 0.001 && dt < 0.2) {
            double measured = Pose.wrap(wanted - lastTurret) / dt;
            // A huge change means our position just got corrected. That's a jump, not a speed, so leave it out.
            if (Math.abs(measured - result.turretRate) < 6) rate = result.turretRate + 0.4 * (measured - result.turretRate);
        }
        lastTurret = wanted;
        lastTurretTime = now.time;

        // "wanted" is for a feed delay from now. The turret needs its order one turret lag ahead.
        double order = wanted + rate * (AimSettings.turretLag - AimSettings.feedDelay);
        result.turretRate = rate;
        result.turretAngle = clamp(order, AimSettings.turretMin, AimSettings.turretMax);
        boolean reached = Math.abs(result.turretAngle - order) < Math.toRadians(1);
        result.turnRobot = reached ? 0 : order - result.turretAngle;

        atTheEnd = result.turretAngle != order;

        // Is the turret about to run out of travel and swing all the way round the other way? Then a ball fed now
        // would leave in the middle of that swing.
        double soon = wanted + rate * AimSettings.feedDelay;
        aboutToSwing = soon > AimSettings.turretMax && soon - 2 * Math.PI >= AimSettings.turretMin
                || soon < AimSettings.turretMin && soon + 2 * Math.PI <= AimSettings.turretMax;
        return reached;
    }

    /**
     * The turret stays put, so the whole robot has to turn. turnRobot is how far it's off right now, and turretRate is
     * how fast that grows if the robot keeps turning the way it is. TurnToAim turns those two into a turning speed.
     */
    private boolean robotOrder(double wanted, Snapshot now) {
        double rate = swing - now.motion.turn;
        double offNow = Pose.wrap(wanted - rate * AimSettings.feedDelay - AimSettings.turretMin);
        atTheEnd = true;
        aboutToSwing = false;
        lastTurretTime = -1;
        result.turretAngle = AimSettings.turretMin;
        result.turretRate = rate;
        result.turnRobot = offNow;
        return Math.abs(offNow) < Math.toRadians(1);
    }

    /** True when the turret is pushed against the end of its travel (or there's no turret), so it isn't following along. */
    private boolean atTheEnd;
    private boolean aboutToSwing;

    /**
     * "rpm" is the speed the wheel needs a feed delay from now. While we drive, that keeps changing, and the wheel
     * runs one wheel lag behind its orders. So send the speed it needs one wheel lag from now, no earlier.
     * And while we drive, only add speed slowly (see wheelRise).
     */
    private double wheelOrder(Snapshot now) {
        double time = now.time, dt = time - lastRpmTime;
        double measured = (rpm - lastRpm) / Math.max(dt, 0.001);
        if (lastRpmTime < 0 || dt < 0 || dt > 0.2) rpmRate = 0;
        else if (dt > 0.001 && Math.abs(measured) < 2000) rpmRate += 0.4 * (measured - rpmRate);     // more is a jump, not driving
        if (dt != 0) { lastRpm = rpm; lastRpmTime = time; }
        double order = clamp(rpm + rpmRate * (AimSettings.wheelLag - AimSettings.feedDelay), AimSettings.wheelMinRpm, AimSettings.wheelMaxRpm);
        boolean driving = Math.hypot(now.motion.vx, now.motion.vy) > 10;
        double since = time - lastOrderTime;
        if (driving && lastOrderTime >= 0 && since >= 0 && since < 0.2) order = Math.min(order, lastOrder + AimSettings.wheelRise * since);
        lastOrder = order;
        lastOrderTime = time;
        return order;
    }

    /** The same direction can be written several ways (10 or -350). Pick the reachable one nearest the turret. */
    private static double nearestTurn(double angle, double turretNow) {
        double best = Pose.wrap(angle);
        double bestCost = Double.MAX_VALUE;
        for (int turns = -1; turns <= 1; turns++) {
            double a = Pose.wrap(angle) + turns * 2 * Math.PI;
            boolean reachable = a >= AimSettings.turretMin && a <= AimSettings.turretMax;
            double cost = Math.abs(a - turretNow) + (reachable ? 0 : 100);
            if (cost < bestCost) {
                bestCost = cost;
                best = a;
            }
        }
        return best;
    }

    // ================================================================== would it go in right now?

    private void judge(Launch launch, Hive hive, Snapshot now, double wheelRpm, boolean reachable) {
        // Where will the turret be when the ball leaves? It slows down as it arrives, so it doesn't keep its speed
        // the whole time. It coasts about turretSettle's worth.
        double settle = Math.max(0.001, AimSettings.turretSettle), wait = AimSettings.feedDelay;
        double following = atTheEnd ? 0 : result.turretRate;
        double shouldBe = result.turretAngle - following * AimSettings.turretLag;
        double off = now.turretAngle - shouldBe + (now.turretRate - following) * settle * (1 - Math.exp(-wait / settle));
        double turretAtRelease = shouldBe + following * wait + off;
        double actualDirection = launch.heading + turretAtRelease + AimSettings.launchSide - trimTurret;

        if (!table.physics) {
            judgeSimply(actualDirection, wheelRpm, reachable);
            return;
        }
        if (!launch.fly(ball, hive, actualDirection, wheelRpm, 0)) {
            result.chance = 0;
        } else {
            result.missRight = ball.right;
            result.missUp = ball.up;
            result.chance = aboutToSwing ? 0 : chanceIn(ball, hive, wheelRpm);
        }
        result.fire = result.chance >= AimSettings.fireChance;
        explain(actualDirection, wheelRpm, reachable);
    }

    /** With no physics: in if the wheel is inside its window and the turret points well inside the opening. */
    private void judgeSimply(double actualDirection, double wheelRpm, boolean reachable) {
        double sideways = Math.abs(Pose.wrap(actualDirection - direction)) * result.distance;
        boolean wheelOk = wheelInWindow(wheelRpm);
        boolean turretOk = sideways < 4 && !aboutToSwing;
        result.chance = wheelOk && turretOk ? 0.9 : 0.1;
        result.fire = wheelOk && turretOk;
        explain(actualDirection, wheelRpm, reachable);
    }

    /**
     * Real shots scatter around where the math says. Each cause (wheel, angle, side, position) spreads
     * the crossing point by some inches. Add them up, then ask how much of that spread is inside the opening.
     */
    private double chanceIn(BallFlight shot, Hive hive, double wheelRpm) {
        double speedToRpm = AimSettings.ballSpeedPerRpm * wheelRpm + AimSettings.ballSpeedOffset;
        double rpmScatter = AimSettings.speedScatter * speedToRpm / AimSettings.ballSpeedPerRpm;
        double aimScatter = Math.hypot(AimSettings.sideScatter, AimSettings.headingScatter);

        // If the robot is really an inch from where it thinks, the whole flight path shifts an inch.
        double intoFace = hive.speedOut(shot.endVy, shot.endVz), upSpeed = hive.speedUpFace(shot.endVy, shot.endVz);
        double slide = hive.side * Math.cos(Math.toRadians(30)) / intoFace;      // face crossings per inch of y
        double rightPerY = -shot.endVx * slide;
        double upPerY = -hive.side * 0.5 - upSpeed * slide;

        // When the robot's speed is changing quickly we can not be sure how fast it will go when the ball leaves.
        // That doubt grows for the whole time the ball is in the air.
        double doubt = AimSettings.accelDoubt * Math.hypot(accelX, accelY) * AimSettings.feedDelay * shot.time;
        double p = Math.hypot(AimSettings.positionScatter, doubt);
        double spreadRight = Math.sqrt(sq(rightPerRad * aimScatter) + sq(rightPerRpm * rpmScatter)
                + sq(rightPerAngle * AimSettings.angleScatter) + sq(p) + sq(rightPerY * p));
        double spreadUp = Math.sqrt(sq(upPerRad * aimScatter) + sq(upPerRpm * rpmScatter)
                + sq(upPerAngle * AimSettings.angleScatter) + sq(upPerY * p));
        return shareInside(shot.right, shot.up, spreadRight, spreadUp, shot.roomLeft, shot.roomRight, shot.roomBottom, shot.roomTop);
    }

    /** Slices the opening into strips and adds up how much of the bell curve lands in each strip. */
    static double shareInside(double right, double up, double spreadRight, double spreadUp,
                              double roomLeft, double roomRight, double roomBottom, double roomTop) {
        spreadRight = Math.max(spreadRight, 0.05);
        spreadUp = Math.max(spreadUp, 0.05);
        double first = -Hive.HALF_WIDTH + roomLeft, last = Hive.HALF_WIDTH - roomRight;
        if (last <= first) return 0;
        int strips = 16;
        double total = 0, width = (last - first) / strips;
        for (int i = 0; i < strips; i++) {
            double left = first + width * i, middle = left + width / 2, end = left + width;
            double inStrip = below((end - right) / spreadRight) - below((left - right) / spreadRight);
            double inHeight = below((Hive.highestUp(middle, roomTop) - up) / spreadUp)
                    - below((Hive.lowestUp(roomBottom) - up) / spreadUp);
            total += inStrip * Math.max(0, inHeight);
        }
        return total;
    }

    /** Share of a bell curve that lies below z. A standard close-enough formula, good to 4 decimals. */
    static double below(double z) {
        if (z > 6) return 1;
        if (z < -6) return 0;
        double t = 1 / (1 + 0.2316419 * Math.abs(z));
        double tail = 0.3989423 * Math.exp(-z * z / 2)
                * t * (0.3193815 + t * (-0.3565638 + t * (1.781478 + t * (-1.821256 + t * 1.330274))));
        return z > 0 ? 1 - tail : tail;
    }

    // ================================================================== saying why

    private void explain(double actualDirection, double wheelRpm, boolean reachable) {
        if (result.fire) {
            result.why = "good shot";
        } else if (!reachable) {
            result.why = "turn the robot, the turret can not reach";
        } else if (aboutToSwing) {
            result.why = "the turret is about to swing around";
        } else {
            double turretOff = Math.toDegrees(Pose.wrap(actualDirection - direction));
            double wheelOff = wheelRpm - rpm;
            if (!wheelInWindow(wheelRpm)) result.why = wheelOff < 0 ? "wheel too slow" : "wheel too fast";
            else if (Math.abs(turretOff) > 2) result.why = "turret still turning";
            else result.why = "not sure enough from here";
        }
    }

    /** The window in the result already includes the driver's trim, and wheelRpm here does not. */
    private boolean wheelInWindow(double wheelRpm) {
        double asReported = wheelRpm * (1 + trimSpeed);
        return asReported >= result.wheelRpmLow && asReported <= result.wheelRpmHigh;
    }

    private AimResult no(String reason) {
        result.why = reason;
        haveLast = false;                                  // start fresh next time, not from an old answer
        return result;
    }

    private static double sq(double v) { return v * v; }

    private static double clamp(double v, double low, double high) {
        return Math.max(low, Math.min(high, v));
    }

    // ================================================================== the moment the ball leaves

    /** Where the shooter will be when the ball leaves, and the push the ball gets from the robot moving. */
    private static class Launch {
        final double turretX, turretY, heading;
        final double vx, vy;
        double x, y;                                       // where the ball leaves

        Launch(Pose pose, Motion motion, double later) {
            heading = pose.heading + motion.turn * later;
            double c = Math.cos(heading), s = Math.sin(heading);
            double offX = AimSettings.turretForward * c - AimSettings.turretLeft * s;
            double offY = AimSettings.turretForward * s + AimSettings.turretLeft * c;
            turretX = pose.x + motion.vx * later + offX;
            turretY = pose.y + motion.vy * later + offY;
            // A turret that is off-centre also swings around as the robot turns.
            vx = motion.vx - motion.turn * offY;
            vy = motion.vy + motion.turn * offX;
            x = turretX;
            y = turretY;
        }

        double directionTo(double px, double py) {
            return Math.atan2(py - turretY, px - turretX);
        }

        void leaveToward(double direction) {
            x = turretX + AimSettings.exitForward * Math.cos(direction);
            y = turretY + AimSettings.exitForward * Math.sin(direction);
        }

        double distanceToAim(Hive hive) {
            return Math.hypot(hive.x - x, hive.yAt(AimSettings.aimUp) - y);
        }

        /** Flies a pretend ball. extraAngle tilts the shot up a little (used to learn what tilting does). */
        boolean fly(BallFlight ball, Hive hive, double direction, double rpm, double extraAngle) {
            leaveToward(direction);
            double speed = AimSettings.ballSpeedPerRpm * rpm + AimSettings.ballSpeedOffset;
            double angle = AimSettings.launchAngle + AimSettings.launchAnglePerRpm * rpm + extraAngle;
            double level = speed * Math.cos(angle);
            return ball.fly(x, y, AimSettings.exitHeight,
                    vx + level * Math.cos(direction), vy + level * Math.sin(direction),
                    speed * Math.sin(angle), hive);
        }
    }
}
