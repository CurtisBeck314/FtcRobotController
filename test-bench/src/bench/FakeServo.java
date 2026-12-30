package bench;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoController;

/**
 * A pretend servo, like the trigger. It takes real time to get where it's told, and nothing tells the code when it's there.
 * It copies the things about the SDK that matter: telling it the same position twice within half a second sends nothing, and
 * a position that got lost on a quiet hub still counts as sent.
 */
public final class FakeServo implements Servo, World.Thing {
    public final String name; final FakeHub hub;
    /** How far it goes in a second, 0 to 1 being the whole way. 2 means half the way takes 0.25 s. */ public double speed = 2;
    /** Where it really is right now. */ public double at;
    /** Where it's going. NaN while it's limp. */ public double goal = Double.NaN;
    /** The last position somebody asked for, even if it's limp by now. */ public double lastTold = Double.NaN;
    public int commandsSent = 0;
    private double known = Double.NaN, knownAt = -1;
    private Direction direction = Direction.FORWARD;

    public FakeServo(FakeHub hub, String name, double at) { this.hub = hub; this.name = name; this.at = at; hub.world.things.add(this); hub.signals.add(() -> !Double.isNaN(goal)); }

    @Override public void step(double dt) {
        if (hub.failsafe()) goLimp();
        if (!Double.isNaN(goal)) at += Math.max(-speed * dt, Math.min(speed * dt, goal - at));
    }
    /** No power. It stays where it is, and the SDK forgets what it said. This happens between two programs. */
    public void goLimp() { goal = known = Double.NaN; }

    @Override public void setPosition(double p) {
        if (!(p >= 0 && p <= 1)) throw new IllegalArgumentException("illegal servo position " + p + " for " + name);
        double q = direction == Direction.FORWARD ? p : 1 - p;
        lastTold = q;
        if (known == q && hub.world.t - knownAt <= 0.5) return;
        known = q; knownAt = hub.world.t; commandsSent++;
        if (hub.command()) goal = q;
    }
    @Override public double getPosition() { return Double.isNaN(known) ? 0 : direction == Direction.FORWARD ? known : 1 - known; }
    @Override public void setDirection(Direction d) { direction = d; }
    @Override public Direction getDirection() { return direction; }
    @Override public void scaleRange(double min, double max) { }
    @Override public ServoController getController() { return hub.servoController; }
    @Override public int getPortNumber() { return 0; }
    @Override public Manufacturer getManufacturer() { return Manufacturer.Lynx; }
    @Override public String getDeviceName() { return "Pretend servo"; }
    @Override public String getConnectionInfo() { return "pretend hub; port 0"; }
    @Override public int getVersion() { return 1; }
    @Override public void resetDeviceConfigurationForOpMode() { }
    @Override public void close() { }
}
