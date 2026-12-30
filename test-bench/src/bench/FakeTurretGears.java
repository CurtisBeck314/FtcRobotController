package bench;

import org.firstinspires.ftc.teamcode.Settings;

/** Two pretend Axon servos on one big gear, and their position wires. A hand can turn it too, but only while both servos are limp. */
public final class FakeTurretGears implements World.Thing {
    /** Degrees of the servo gear. The turret turns half as far, the other way. */ public double servo, speed, hand;
    /** Less power than this doesn't get it going. */ public double sticky = 0.12;
    /** Once it's going, this much power gets lost to rubbing. */ public double drag = 0.08;
    /** How late the servos are: first nothing happens, then they speed up. */ public double deaf = 0.025, lag = 0.04;
    /** Something holds the turret. */ public boolean jammed;
    /** The spot a oneSpot servo goes to at power 0. */ public double spot = 0;
    /** The second servo is upside down. It turns the other way, and so does its wire. */ public boolean flip;
    /** The only servo with a gear on, 0 or 1. Its wire is in the first socket. -1: both of them have one. */ public int only = -1; /** The empty second socket copies the first one. */ public boolean copycat;
    public double farLeft, farRight, start = 70, low = 0.04, high = 3.27; public boolean secondWire = true, wires = true, glitches = true;
    /** What a wire keeps saying after it came loose. NaN if it's fine. */ public final double[] frozen = {Double.NaN, Double.NaN};
    private final double[] last = {0.5, 0.5}, crossed = {-1, -1}; private final java.util.ArrayDeque<double[]> orders = new java.util.ArrayDeque<>();
    private final FakeHub hub; private final FakeSpinningServo[] servos;
    public FakeTurretGears(FakeHub hub, FakeSpinningServo... servos) { this.hub = hub; this.servos = servos; hub.world.things.add(this); step(0); }
    public double turret() { return -servo / 2; }
    public void setTurret(double degrees) { servo = -2 * degrees; speed = 0; step(0); farLeft = Math.max(0, degrees); farRight = Math.min(0, degrees); }
    @Override public void step(double dt) {
        double want = 0; int on = 0; boolean push = false;
        for (FakeSpinningServo s : servos) {
            if (!s.isPwmEnabled() || s.dead || only >= 0 && s != servos[only]) continue;
            on++; double p = flip && s == servos[1] ? -s.power : s.power, a = Math.abs(p), w = Math.signum(p) * Math.max(0, Math.min(1, (a - drag) / (0.5 - drag))) * 430;      // 0.5 is already full speed for an Axon
            if (s.oneSpot) { double off = spot + p * 157 - servo; w = Math.max(-430, Math.min(430, off * 15)); if (Math.abs(off) > 4) push = true; } else if (a > sticky || a > drag && Math.abs(speed) > 20) push = true;
            want += w;
        }
        orders.add(new double[]{hub.world.t, on == 0 ? hand : push ? want / on : 0}); while (orders.size() > 1 && orders.peek()[0] < hub.world.t - (on == 0 ? 0 : deaf)) orders.poll();
        speed += (orders.peek()[1] - speed) * Math.min(1, dt / lag); if (jammed) speed = 0; servo += speed * dt;
        farLeft = Math.max(farLeft, turret()); farRight = Math.min(farRight, turret());
        for (int i = 0; i < 2; i++) { double turn = ((flip && i == 1 ? -servo : servo) + start + 130 * i) / 360; turn -= Math.floor(turn); double v = low + (high - low) * turn; if (Math.abs(turn - last[i]) > 0.5) crossed[i] = hub.world.t; last[i] = turn; if (glitches && hub.world.t - crossed[i] < 0.004) v = 1.7; hub.analog[i] = i == 1 && only >= 0 ? copycat ? hub.analog[0] * 0.97 : 0.02 : !wires || i == 1 && !secondWire ? 0.02 : !Double.isNaN(frozen[i]) ? frozen[i] : v + 0.004 * Math.sin(hub.world.t * 911); }
    }
    /** What "Turret Servo Check" would have measured on this one. */
    public void setItUp() {
        Settings.Turret.SERVOS_CHECKED = true; Settings.Names.TURRET_SPIN_1_REVERSED = Settings.Names.TURRET_SPIN_2_REVERSED = true;
        Settings.Turret.WIRE_SOCKET = 0; Settings.Turret.BACKUP_SOCKET = 1; Settings.Turret.WIRE_CLIMBS_LEFT = Settings.Turret.BACKUP_CLIMBS_LEFT = false; Settings.Turret.WIRE_LOW = Settings.Turret.BACKUP_LOW = low; Settings.Turret.WIRE_HIGH = Settings.Turret.BACKUP_HIGH = high;
        Settings.Turret.WIRE_FRONT = low + (high - low) * ((start / 360) % 1); Settings.Turret.BACKUP_FRONT = low + (high - low) * (((start + 130) / 360) % 1);
        Settings.Turret.SERVO_LEAST_POWER = drag; Settings.Turret.SERVO_TOP_SPEED = 215 / (0.5 - drag) * (1 - drag); Settings.Turret.SERVO_LATE_SECONDS = deaf + lag;
    }
}
