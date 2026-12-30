package org.firstinspires.ftc.teamcode.aim;

/**
 * Turns the voltage on the two position wires into the angle of the turret. 0 is the robot's front, left is plus, degrees.
 *
 * Each turret servo has an extra wire. Its voltage climbs from about 0 to 3.3 while the servo makes one turn. Then it
 * drops back to 0 and starts over. The turret has twice as many teeth as the servo, so one servo turn is only half a
 * turret turn. That makes two problems, and this class solves both:
 *
 *   1. The voltage jumps back to 0 in the middle of a move. We look every loop, and between two loops the turret can
 *      only move a few degrees. So if it seems to jump half a turn, it didn't. We just started the next servo turn.
 *   2. When the robot turns on, one voltage fits several directions, half a turn apart. The cables only let it turn from
 *      90 right to 180 left. So if it points between front and left, only one of them is possible, and we're sure.
 *      Otherwise we go by the angle from a moment ago. If that one is old, somebody could have turned the turret by hand since
 *      then. So then we aren't sure until a person looks, or turns it by hand to between front and left.
 *
 * With both wires working we take the middle of the two. If one says something strange for a moment, we go by the other.
 * If one stops moving while the other moves, it came loose, and we go on with one. If both move and still say different
 * things, isGood() turns false. Then leave the turret alone and let the whole robot turn.
 */
public final class TurretAngle {
    /** How far the turret turns while a servo turns once. 120 teeth on the turret, 60 on the servo. "Turret Tune" goes by it too. */
    public static double DEGREES_PER_SERVO_TURN = 180;
    /** The two wires never agree perfectly, because gears have some play. More than this many degrees apart and one is wrong. */
    public static double MOST_APART = 6;
    /** Something strange for this many seconds isn't a hiccup any more. */
    public static double PATIENCE = 0.06;
    /** How far the cables let the turret turn. It can't be past these when the robot turns on. */
    public static double FARTHEST_RIGHT = -90, FARTHEST_LEFT = 180;
    /** Our own two ends. The servo never goes past them, so a saved angle that says so is wrong: a hand turned it since. */
    public double ownRight = FARTHEST_RIGHT, ownLeft = FARTHEST_LEFT;
    /** The saved angle has to be this close to what the voltage says. We don't save every small move, so it's a bit old. */
    public static double SAVED_FITS = 25;
    /** With no good reading from either wire for this many seconds, we give up. Any longer and it could be half a turn off. */
    public static double GIVE_UP = 0.3;
    /** A wire that fell out reads less than this many volts. On the real hub, empty sockets said 0.000 to 0.001 (Dec 29). */
    public static double UNPLUGGED = 0.006;

    /** One servo's position wire. */
    public static final class Wire {
        /** The voltage when the turret faces the front. */
        public double front = 1.65;
        /** The lowest and highest voltage it ever gives. */
        public double low = 0, high = 3.3;
        /** True if the voltage climbs when the turret turns left. */
        public boolean climbsLeft = true;

        private double angle, rate;         // what this wire says, in degrees and degrees per second
        private double agreed;              // what it said when both wires still agreed
        private boolean makesSense;         // this loop
        private double lastGood;            // when it last made sense
        private double lastVoltage;         // when it last gave more than about 0 volts
        private double looseSince = -1;     // since when it made no sense. -1 if it does
        private boolean lost;               // it made no sense for a while. It gets back in when it says the same as the other one
        private boolean broken;             // it stopped moving, or never had a voltage. We don't look at it any more
        private boolean alone;              // there's no other wire that works
        private double before;              // the voltage last loop
        private boolean jumped;             // it suddenly said another angle and stuck to it
        private int strange;                // how many strange ones in a row fit each other
        private double strangeAngle, strangeTime;

        /** The turret angle for this voltage. It fits many angles, one servo turn apart. This is the one closest to `near`. */
        private double closestTo(double near, double volts) {
            double turns = (volts - front) / (high - low) * (climbsLeft ? 1 : -1);
            return near + Math.IEEEremainder(turns * DEGREES_PER_SERVO_TURN - near, DEGREES_PER_SERVO_TURN);
        }

        /** How many degrees it is from here to the closest place where the voltage jumps from 3.3 to 0. */
        private double toJump(double degrees) {
            double turns = (front - low) / (high - low) + (climbsLeft ? 1 : -1) * degrees / DEGREES_PER_SERVO_TURN;
            return (climbsLeft ? 1 : -1) * (Math.rint(turns) - turns) * DEGREES_PER_SERVO_TURN;
        }

        /** The turret can only have moved a little since the last loop. That tells us which turn it's on, and what's nonsense. */
        private void follow(double volts, double shift, double time) {
            makesSense = false;
            if (broken) return;
            double dt = lost ? 0.012 : time - lastGood, expected = angle + rate * Math.min(dt, 0.2);
            double seen = closestTo(expected - shift, volts) + shift;
            // Standing right where 3.3 volts turns into 0, a wire can say anything, something else every loop. The other wire helps then.
            // Without one: if it's close to that place and the voltage jumps around, that's where it is.
            boolean atJump = alone && Math.abs(rate) < 40 && Math.abs(toJump(expected - shift)) < 6;
            boolean wild = atJump && dt < 0.05 && Math.abs(volts - before) > 0.2;        // in a slow loop it can really have turned that far
            before = volts;
            if (volts > UNPLUGGED) lastVoltage = time;
            // A real one only reads 0 for a moment, or a bit longer if it stands right there.
            boolean dead = volts > 4 || time - lastVoltage > (atJump ? GIVE_UP : PATIENCE);
            if (wild && !dead) seen = expected + toJump(expected - shift);
            else if (dead || !(Math.abs(seen - expected) < (lost || volts < UNPLUGGED ? 3.5 : 3 + Math.min(60, 200 * dt + 3000 * dt * dt)))) {
                if (dead || !alone || volts < UNPLUGGED) return;
                // Strange. But if three strange ones in a row fit each other, then they're right and the angle before was wrong.
                double between = time - strangeTime;
                strange = Math.abs(seen - strangeAngle) < 2 + 350 * between ? strange + 1 : 1;
                if (strange == 3) rate = (seen - strangeAngle) / between;
                strangeAngle = seen;
                strangeTime = time;
                if (strange < 3) return;
                if (Math.abs(seen - expected) > 20) { broken = jumped = true; return; }       // a turret can't do that, so something's wrong with the wire
                angle = seen - rate * dt;
            }
            strange = 0;
            rate = smooth(rate, (seen - angle) / dt, dt);
            angle = seen;
            lastGood = time;
            makesSense = true;
            lost = false;
        }
    }

    public final Wire one = new Wire(), two = new Wire();
    /** False if there's only one wire. */
    public boolean hasTwo = true;

    private double angle, rate, lastTime, lastSense;
    private double savedAngle, steadySince;  // from start()
    private boolean savedIsNew;
    private double difference;              // what wire 1 usually says minus what wire 2 says
    private double apartSince = -1;
    private boolean started, sure, good;
    private boolean maybeOutside;           // a hub was quiet for so long that the turret may have gone past an end
    private boolean doubt;                  // somebody says it points at the front, and we think it points at the back
    private String problem = "";

    /**
     * Call this once, in INIT. You can call it again if somebody turned the turret by hand.
     *
     * POWER FIRST: the hub gives its servo sockets no power until one of its servos gets a signal. Without power the wire says
     * nothing. So give power, wait half a second, and only then call this.
     *
     * @param volts1 the voltage of wire 1. NaN if there isn't one, or the hub didn't answer. Same for volts2
     * @param saved  the angle this class said last time, even if the robot was off in between. NaN if you don't have one
     * @param isNew  true if that was so short ago that nobody can have turned the turret by hand. If not, it's only our best guess
     */
    public void start(double time, double volts1, double volts2, double saved, boolean isNew) {
        one.broken = two.broken = one.jumped = two.jumped = false;
        savedAngle = saved;
        savedIsNew = isNew;
        steadySince = time;
        maybeOutside = doubt = false;
        begin(time, volts1, volts2, FARTHEST_RIGHT - 10, FARTHEST_LEFT + 10, saved);
    }

    /**
     * Call this instead of look() when a hub was quiet for more than GIVE_UP seconds and the servos may have kept turning.
     * The turret is now somewhere between the angles `from` and `to`, give or take 15 degrees. If just one angle in there
     * fits the voltage, it goes on from that. Otherwise isSure() turns false, like in start().
     */
    public void afterSilence(double time, double volts1, double volts2, double from, double to) {
        if (!started) return;
        if (!sure) {            // then the servos were off, so it's still about where we guessed
            boolean outside = maybeOutside;
            start(time, volts1, volts2, angle, false);
            maybeOutside = outside;
            sure &= !outside;
            return;
        }
        begin(time, volts1, volts2, Math.min(from, to) - 15, Math.max(from, to) + 15, Double.NaN);
        maybeOutside = !sure && (Math.min(from, to) - 15 < FARTHEST_RIGHT - 13 || Math.max(from, to) + 15 > FARTHEST_LEFT + 13);
    }

    /** Works out where the turret is, if it can only be between `low` and `high`. */
    private void begin(double time, double volts1, double volts2, double low, double high, double saved) {
        started = good = true;
        sure = false;
        rate = one.rate = two.rate = difference = 0;
        lastTime = lastSense = one.lastGood = two.lastGood = one.lastVoltage = two.lastVoltage = time;
        apartSince = -1;
        one.lost = two.lost = false;
        one.looseSince = two.looseSince = -1;
        if (!isPlugged(volts1)) one.broken = true;
        if (!hasTwo || !isPlugged(volts2)) two.broken = true;
        if (saved >= low && saved <= high) angle = saved;       // still our best guess if no wire says anything
        if (one.broken && two.broken) { quit("The turret position wire gives no voltage. Turn the turret a little by hand. Still nothing? Then the servo has no power, or the wire is loose."); return; }
        Wire use = one.broken ? two : one;
        double volts = one.broken ? volts2 : volts1;

        angle = use.closestTo(0, volts);            // the one in the front half
        int possible = 0;
        double fits = angle;
        for (double a = angle - 3 * DEGREES_PER_SERVO_TURN; a <= high; a += DEGREES_PER_SERVO_TURN)
            if (a >= low) { possible++; fits = a; }
        if (possible == 1) {
            angle = fits;
            sure = true;
        } else if (Math.abs(use.closestTo(saved, volts) - saved) < SAVED_FITS && use.closestTo(saved, volts) > ownRight - 6
                && use.closestTo(saved, volts) < ownLeft + 6) {
            angle = use.closestTo(saved, volts);
            sure = savedIsNew;
        }
        one.angle = one.agreed = one.closestTo(angle, volts1);
        two.angle = two.agreed = two.closestTo(angle, volts2);
        if (!one.broken && !two.broken) {
            difference = one.angle - two.angle;
            if (Math.abs(difference) > MOST_APART) { quit("The two turret position wires disagree. Run Turret Tune again."); return; }
        }
        problem = sure ? "" : QUESTION;
    }

    private static final String QUESTION = "WHERE DOES THE TURRET POINT? Turn it by hand to about 45 degrees LEFT of the front, until this goes away. "
            + "(Or point it at the front, look that it really does, and hold A for a second.)";

    /** Somebody looked, and says that the turret points at the front. False if the voltage says that it can't be the front. */
    public boolean someoneChecked() {
        if (!started || !good) return false;
        double front = Math.IEEEremainder(angle, DEGREES_PER_SERVO_TURN);       // our guess could be half a turn off
        if (Math.abs(front) > 25) {
            if (!sure) problem = QUESTION + " A DIDN'T COUNT, because the position wire says this isn't the front. If it really is, run Turret Tune again.";
            return false;
        }
        // We think that it points at the back? Then one of us is wrong, or A was only held by accident. So ask once more.
        doubt = Math.abs(front - angle) > 1 && (sure || !doubt);
        if (!doubt) goTo(front);
        sure = !doubt;
        if (sure) maybeOutside = false;
        problem = sure ? "" : QUESTION + " I THOUGHT IT POINTS AT THE BACK. If it really points at the front, let go of A and hold it once more.";
        return true;
    }

    /** The same voltage, but another half turn. */
    private void goTo(double other) {
        double shift = other - angle;
        angle = other;
        for (Wire w : new Wire[]{one, two}) { w.angle += shift; w.agreed += shift; }
    }

    /** Not sure yet, but now it points somewhere between front and left, where only one angle is possible? Then we know it after all. */
    private void maybeSureNow() {
        if (maybeOutside || Math.abs(rate) > 200) return;       // past an end, the other half turn is possible after all
        double front = Math.IEEEremainder(angle, DEGREES_PER_SERVO_TURN);
        if (front - DEGREES_PER_SERVO_TURN > FARTHEST_RIGHT - 13 || front + DEGREES_PER_SERVO_TURN < FARTHEST_LEFT + 13) return;
        goTo(front);
        sure = true;
    }

    /** Call this every loop, before you use the angle. */
    public void look(double time, double volts1, double volts2) {
        if (!started || !good || time <= lastTime) return;
        // Right where 3.3 volts turns into 0, one voltage can be nonsense. If that was the first one we saw, start over. The turret stands
        // still at the start, so nothing should change in the first tenth of a second.
        Wire only = !hasTwo || two.broken ? one : one.broken ? two : null;
        if (only != null && time - steadySince < 0.1 && Math.abs(only.closestTo(angle, only == one ? volts1 : volts2) - angle) > 10) {
            start(time, volts1, volts2, savedAngle, savedIsNew);
            return;
        }
        double dt = time - lastTime;
        lastTime = time;

        one.alone = !hasTwo || two.broken;
        two.alone = one.broken;
        one.follow(volts1, 0, time);
        two.follow(volts2, difference, time);
        if (one.makesSense || two.makesSense) lastSense = time;
        else if (hasJumped()) { quit("The turret's position wire jumped to another angle. Is its plug loose?"); return; }
        else if (time - lastSense > GIVE_UP) { quit("The turret position wires stopped making sense."); return; }

        double expected = angle + rate * Math.min(dt, 0.2), now;
        if (!one.makesSense || !two.makesSense) apartSince = -1;
        if (one.makesSense && two.makesSense) {
            double apart = one.angle - two.angle;
            if (Math.abs(apart) < 2) { one.agreed = one.angle; two.agreed = two.angle; }
            if (Math.abs(apart) < MOST_APART) {
                now = (one.angle + two.angle) / 2;
                difference += apart * Math.min(1, dt);      // learn their usual difference, slowly
                apartSince = -1;
            } else {
                now = Math.abs(one.angle - expected) < Math.abs(two.angle - expected) ? one.angle : two.angle;
                if (apartSince < 0) apartSince = time;
                Wire stopped = findTheStoppedOne();
                if (time - apartSince > 0.02 && stopped != null) {
                    stopped.broken = true;
                    now = stopped == one ? two.angle : one.angle;
                } else if (time - apartSince > PATIENCE) {
                    quit("The two turret position wires disagree. A gear may have slipped.");
                    return;
                }
            }
        } else if (one.makesSense) now = one.angle;
        else if (two.makesSense) now = two.angle;
        else now = expected;                                // no reading this loop, so guess it kept going

        rate = smooth(rate, one.makesSense || two.makesSense ? (now - angle) / dt : 0, dt);
        angle = now;
        for (Wire w : new Wire[]{one, two}) {
            if (!w.makesSense && lastSense == time && time - w.lastGood > PATIENCE) w.lost = true;
            if (w.lost) { w.angle = angle; w.rate = rate; }
            if (w.makesSense) w.looseSince = -1;
            else if (w.looseSince < 0) w.looseSince = time;
        }
        if (!sure) maybeSureNow();
        if (sure) problem = !hasTwo ? "" : isLoose(one) ? "Turret position wire 1 came loose. Going by the other one."
                : isLoose(two) ? "Turret position wire 2 came loose. Going by the other one." : "";
    }

    private boolean isLoose(Wire w) { return w.looseSince >= 0 && lastTime - w.looseSince > 0.5; }

    /** A new speed, a little smoothed, or every wiggle looks like a move. And a real turret can't change its speed in no time. */
    private static double smooth(double rate, double seen, double dt) {
        double change = dt / (dt + 0.025) * (seen - rate), most = 6000 * dt;
        return rate + Math.max(-most, Math.min(most, change));
    }

    /**
     * A loose wire often keeps saying the same number. So the one that hardly moved since they last agreed is the wrong one.
     */
    private Wire findTheStoppedOne() {
        double moved1 = Math.abs(one.angle - one.agreed), moved2 = Math.abs(two.angle - two.agreed);
        if (moved1 < 1.5 && moved2 > 4) return one;
        if (moved2 < 1.5 && moved1 > 4) return two;
        return null;
    }

    private void quit(String why) {
        good = false;
        rate = 0;
        problem = why + " The turret stays off and the whole robot turns to aim.";
    }

    /** These wires never go over 3.3. One that fell out says 0.000 to 0.001, and a real one never sits that low. */
    private static boolean isPlugged(double volts) { return volts > UNPLUGGED && volts < 4; }

    /** Degrees from the front. Left is plus. Past half a turn it keeps counting: 170, 180, 190. */
    public double getAngle() { return angle; }
    /** Degrees per second. */
    public double getRate() { return rate; }
    /** False: we don't know where it points right now. Turn the turret servos off. After a hiccup it can come back. */
    public boolean isGood() { return started && good && lastTime - lastSense <= PATIENCE; }
    /** True: a wire jumped to another angle and stayed there. Then don't start over with it in the same program. */
    public boolean hasJumped() { return one.jumped || two.jumped; }
    /** False until the saved angle fits, or somebody checked. Don't move the turret before that, or it could wind up its wires. */
    public boolean isSure() { return isGood() && sure; }
    /** For the Driver Station. Blank if everything is fine. */
    public String getProblem() { return problem; }
}
