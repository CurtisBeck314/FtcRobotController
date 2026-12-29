package bench;

/** Two pretend Axon servos on one big gear, and their position wires. A hand can turn it too, but only while both servos are limp. */
public final class FakeTurretGears implements World.Thing {
    /** Degrees of the servo gear. The turret turns half as far, the other way. */ public double servo, speed, hand;
    /** Less power than this doesn't move it. */ public double sticky = 0.12;
    /** The spot a oneSpot servo goes to at power 0. */ public double spot = 0;
    public double farLeft, farRight, start = 70; public boolean secondWire = true, wires = true, glitches = true;
    private final double[] last = {0.5, 0.5}, crossed = {-1, -1};
    private final FakeHub hub; private final FakeSpinningServo[] servos;
    public FakeTurretGears(FakeHub hub, FakeSpinningServo... servos) { this.hub = hub; this.servos = servos; hub.world.things.add(this); step(0); }
    public double turret() { return -servo / 2; }
    @Override public void step(double dt) {
        double want = 0; int on = 0; boolean push = false;
        for (FakeSpinningServo s : servos) {
            if (!s.isPwmEnabled() || s.dead) continue;
            on++; double p = s.power, w = Math.abs(p) < 0.015 ? 0 : Math.max(-1, Math.min(1, p / 0.5)) * 430;      // 0.5 is already full speed for an Axon
            if (s.oneSpot) { double off = spot + p * 157 - servo; w = Math.max(-430, Math.min(430, off * 15)); if (Math.abs(off) > 4) push = true; } else if (Math.abs(p) > sticky) push = true;
            want += w;
        }
        want = on == 0 ? hand : push ? want / on : 0; speed += (want - speed) * Math.min(1, dt / 0.04); servo += speed * dt;
        farLeft = Math.max(farLeft, turret()); farRight = Math.min(farRight, turret());
        for (int i = 0; i < 2; i++) { double turn = (servo + start + 130 * i) / 360; turn -= Math.floor(turn); double v = 3.3 * turn; if (Math.abs(turn - last[i]) > 0.5) crossed[i] = hub.world.t; last[i] = turn; if (glitches && hub.world.t - crossed[i] < 0.004) v = 1.7; hub.analog[i] = !wires || i == 1 && !secondWire ? 0.02 : v + 0.004 * Math.sin(hub.world.t * 911); }
    }
}
