package bench;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.ServoController;

/** A pretend spinning servo (the SDK calls it a CRServo), like the two on the turret. It holds still at 0, but only if somebody sent that 0. */
public final class FakeSpinningServo implements CRServo, com.qualcomm.robotcore.hardware.PwmControl, World.Thing {
    public final String name; final FakeHub hub;
    /** NaN while it's limp, so a hand can push it around. */ public double power = Double.NaN;
    private double known = Double.NaN, knownAt = -1; /** Programmed to go to one spot, like the Trigger. */ public boolean oneSpot; /** It gets the signal but doesn't turn. */ public boolean dead;
    private Direction direction = Direction.FORWARD;

    public FakeSpinningServo(FakeHub hub, String name) { this.hub = hub; this.name = name; hub.world.things.add(this); hub.signals.add(this::isPwmEnabled); }

    @Override public void step(double dt) { if (hub.failsafe()) goLimp(); }
    public void goLimp() { power = known = Double.NaN; }
    public boolean isHolding() { return power == 0; }
    public boolean isTurning() { return !Double.isNaN(power) && power != 0; }

    @Override public void setPower(double p) {
        if (Double.isNaN(p)) throw new IllegalArgumentException("servo " + name + " given NaN power");
        double q = (direction == Direction.FORWARD ? 1 : -1) * Math.max(-1, Math.min(1, p)) + 0.0;     // + 0.0 turns -0 into 0
        if (known == q && hub.world.t - knownAt <= 0.5) return;
        known = q; knownAt = hub.world.t;
        if (hub.command()) power = q;
    }
    @Override public double getPower() { return Double.isNaN(known) ? 0 : (direction == Direction.FORWARD ? 1 : -1) * known; }
    @Override public void setDirection(Direction d) { direction = d; }
    @Override public Direction getDirection() { return direction; }
    @Override public ServoController getController() { return hub.servoController; }
    @Override public int getPortNumber() { return name.equals("Turret2") ? 4 : 1; }
    @Override public Manufacturer getManufacturer() { return Manufacturer.Lynx; }
    @Override public String getDeviceName() { return "Pretend spinning servo"; }
    @Override public String getConnectionInfo() { return "pretend hub; port 0"; }
    @Override public int getVersion() { return 1; }
    @Override public void resetDeviceConfigurationForOpMode() { }
    @Override public void close() { }
    @Override public void setPwmRange(PwmRange range) { }
    @Override public PwmRange getPwmRange() { return PwmRange.defaultRange; }
    @Override public void setPwmEnable() { if (Double.isNaN(power)) power = 0; }
    @Override public void setPwmDisable() { if (hub.command()) goLimp(); }
    @Override public boolean isPwmEnabled() { return !Double.isNaN(power); }
    @Override public void setPulseWidth(double us) { setPower((us - 1500) / 900); }
    @Override public double getPulseWidth() { return 1500 + 900 * getPower(); }
}
