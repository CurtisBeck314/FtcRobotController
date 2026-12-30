package bench;

import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * A pretend motor on a pretend REV hub. It copies the things about the real one that matter:
 * the encoder counts in whole ticks, the hub's speed reading is ticks over the last 50 ms (so it
 * is late and moves in jumps of 20 ticks per second), and every command takes a couple of ms.
 */
public final class FakeMotor implements DcMotorEx, World.Thing {
    /** What the motor shaft is turning. speed and load are in rad/s and N*m at the motor's output shaft. */
    public interface Load { double step(double torque, double dt); double angle(); double speed(); }

    /** A simple spinning weight with rubbing. */
    public static class Spin implements Load {
        public double inertia, rubNm, dragNmPerRadS, w, a;
        public double extraNm = 0;       // braking put on by a ball
        public Spin(double inertia, double rubNm, double drag) { this.inertia = inertia; this.rubNm = rubNm; this.dragNmPerRadS = drag; }
        @Override public double step(double torque, double dt) {
            double t = torque - dragNmPerRadS * w - Math.signum(w) * extraNm;
            double rub = rubNm;
            if (Math.abs(w) < 0.05 && Math.abs(t) <= rub) { w = 0; }
            else {
                double before = w;
                w += (t - Math.signum(w == 0 ? t : w) * rub) / inertia * dt;
                if (before != 0 && Math.signum(before) != Math.signum(w) && Math.abs(torque) < rub) w = 0;
            }
            a += w * dt;
            return w;
        }
        @Override public double angle() { return a; }
        @Override public double speed() { return w; }
    }

    public final String name;
    public MotorSpec spec;
    public Load load;
    public final FakeHub hub;
    public int port;
    /** +1 if positive power (FORWARD) makes the load's positive direction, -1 if it's mounted the other way. */
    public int mounted = 1;
    /** gm0 and the motor chip's datasheet: a REV hub lets go between pulses, so partial power never pulls a fast motor back. */
    public static boolean COASTS = !"false".equals(System.getProperty("coasts"));
    public boolean encoderPlugged = true, encoderBackward = false;
    /** The count the hub got stuck at when the encoder wire fell out. NaN while it's fine. */
    public double stuckAt = Double.NaN;
    public void wireFallsOut() { stuckAt = rawTicks(); }
    public boolean powerPlugged = true;
    /** Number of motors sharing this load through the same shaft (they each push). */
    public double power = 0;            // as commanded, before direction
    public double amps = 0;
    /** On the real robot the hub's amps were as late as its speed (Dec 29). */
    public static double AMPS_LATE = Double.parseDouble(System.getProperty("late", "0.036")); double ampsReading = 0;
    public double shaftTorque = 0;
    public double hubOutput = 0;        // what the hub is really applying, before "mounted"

    private Direction direction = Direction.FORWARD;
    private RunMode mode = RunMode.RUN_WITHOUT_ENCODER;
    private ZeroPowerBehavior zero = ZeroPowerBehavior.BRAKE;
    private double targetTps = 0;
    private int targetPos = 0;
    private boolean enabled = true;
    private double zeroTicks = 0;
    public PIDFCoefficients velPidf = new PIDFCoefficients(10, 3, 0, 0);
    private double integral = 0, pidTimer = 0;
    private final double[] history = new double[101]; private int head = 0; private double histTimer = 0;
    double hubVelocity = 0;

    public FakeMotor(FakeHub hub, String name, MotorSpec spec, Load load, int mounted) {
        this.hub = hub; this.name = name; this.spec = spec; this.load = load; this.mounted = mounted;
        hub.motors.add(this); hub.world.things.add(this); port = hub.motors.size() - 1;
    }

    /** True for the motor that moves the load forward each step (when two motors share one wheel). */
    public boolean drivesLoad = true;
    public FakeMotor partner = null;

    /** The encoder wire of this other motor is in our socket. */ public FakeMotor wireFrom = null;
    double rawTicks() { if (!Double.isNaN(stuckAt)) return stuckAt; if (wireFrom != null) return wireFrom.load.angle() / (2 * Math.PI) * wireFrom.spec.ticksPerRev; return encoderPlugged ? (encoderBackward ? -1 : 1) * mounted * load.angle() / (2 * Math.PI) * spec.ticksPerRev - zeroTicks : 0; }

    @Override public void step(double dt) {
        double volts = hub.world.battery.volts;
        // hub-side velocity reading: whole ticks over the last 50 ms
        histTimer += dt;
        if (histTimer >= 0.000999) {
            histTimer = 0;
            double nowTicks = Math.floor(rawTicks());
            double old = history[(head + 51) % 101];
            history[head] = nowTicks; head = (head + 1) % 101;
            hubVelocity = (nowTicks - old) / 0.050;
        }
        double out;
        if (hub.failsafe()) safed = true;
        if (!enabled || !powerPlugged || safed) out = 0;
        else if (mode == RunMode.RUN_USING_ENCODER) {
            pidTimer += dt;
            if (pidTimer >= 0.010) {
                double err = targetTps - hubVelocity;
                integral += err * pidTimer;
                double max = 32767;
                double f = velPidf.f != 0 ? velPidf.f : 32767.0 / (spec.freeRpm / 60 * spec.ticksPerRev);
                double u = (f * targetTps + velPidf.p * err + velPidf.i * integral) / max;
                if (Math.abs(u) > 1) { integral -= err * pidTimer; u = Math.signum(u); }
                hubOutput = u; pidTimer = 0;
            }
            out = targetTps == 0 ? 0 : hubOutput;
        } else if (mode == RunMode.RUN_TO_POSITION) {
            double err = targetPos - Math.floor(rawTicks());
            out = Math.max(-Math.abs(power), Math.min(Math.abs(power), err * 0.02));
        } else if (mode == RunMode.STOP_AND_RESET_ENCODER) out = 0;
        else out = power;
        hubOutput = out;
        double wMotor = mounted * load.speed();
        double current;
        if (!enabled || !powerPlugged || (out == 0 && zero == ZeroPowerBehavior.FLOAT)) current = 0;
        else current = (out * volts - spec.ke * wMotor) / spec.ohms;
        if (COASTS && out != 0 && Math.abs(out) < 1 && current * out < 0) current = 0;
        current = Math.max(-20, Math.min(20, current));
        amps = Math.abs(current);
        ampsReading += (amps - ampsReading) * dt / AMPS_LATE;
        hub.world.battery.amps += Math.max(0, current * out);
        shaftTorque = mounted * current * spec.kt;
        if (drivesLoad) load.step(shaftTorque + (partner != null ? partner.shaftTorque : 0), dt);
    }

    private int sign() { return direction == Direction.FORWARD ? 1 : -1; }

    // ---- the parts the FTC code calls ----
    @Override public void setPower(double p) {
        if (Double.isNaN(p)) throw new IllegalArgumentException("motor " + name + " given NaN power");
        if (p > 1.000001 || p < -1.000001) throw new IllegalArgumentException("motor " + name + " given power " + p);
        double q = sign() * Math.max(-1, Math.min(1, p));
        if (known == q && hub.world.t - knownAt <= 0.5) return;       // the SDK's LastKnown: same power within half a second isn't sent
        known = q; knownAt = hub.world.t; commandsSent++;
        if (!hub.command()) return;                                    // the hub never got it
        power = q; safed = false;
        targetTps = power * spec.freeRpm / 60 * spec.ticksPerRev;
    }
    public int commandsSent = 0; double known = Double.NaN, knownAt = -1; public boolean safed = false;
    @Override public double getPower() { return sign() * (Double.isNaN(known) ? power : known); }
    /** what the hub is really doing */ public double real() { return safed ? 0 : sign() * power; }
    @Override public void setDirection(Direction d) { direction = d; }
    @Override public Direction getDirection() { return direction; }
    @Override public int getCurrentPosition() { hub.read(); return sign() * (int) Math.floor(hub.cachedPos(this)); }
    @Override public double getVelocity() { hub.read(); return sign() * hub.cachedVel(this); }
    @Override public double getVelocity(AngleUnit u) { double r = getVelocity() / spec.ticksPerRev * 2 * Math.PI; return u == AngleUnit.DEGREES ? Math.toDegrees(r) : r; }
    @Override public void setVelocity(double tps) { hub.command(); mode = RunMode.RUN_USING_ENCODER; targetTps = sign() * tps; power = targetTps / (spec.freeRpm / 60 * spec.ticksPerRev); }
    @Override public void setVelocity(double r, AngleUnit u) { setVelocity((u == AngleUnit.DEGREES ? Math.toRadians(r) : r) / (2 * Math.PI) * spec.ticksPerRev); }
    @Override public void setMode(RunMode m) {
        hub.command();
        if (m == RunMode.STOP_AND_RESET_ENCODER) { zeroTicks += rawTicks(); java.util.Arrays.fill(history, 0); power = 0; targetTps = 0; }
        integral = 0; mode = m;
    }
    @Override public RunMode getMode() { return mode; }
    @Override public void setZeroPowerBehavior(ZeroPowerBehavior z) { zero = z; }
    @Override public ZeroPowerBehavior getZeroPowerBehavior() { return zero; }
    @Override public void setPowerFloat() { zero = ZeroPowerBehavior.FLOAT; setPower(0); }
    @Override public boolean getPowerFloat() { return zero == ZeroPowerBehavior.FLOAT && power == 0; }
    @Override public double getCurrent(CurrentUnit u) { if (!hub.command() || !hub.answered) return 0; return u == CurrentUnit.AMPS ? ampsReading : ampsReading * 1000; }
    @Override public double getCurrentAlert(CurrentUnit u) { return 5; }
    @Override public void setCurrentAlert(double c, CurrentUnit u) { }
    @Override public boolean isOverCurrent() { return amps > 9; }
    @Override public void setMotorEnable() { enabled = true; }
    @Override public void setMotorDisable() { enabled = false; }
    @Override public boolean isMotorEnabled() { return enabled; }
    @Override public void setPIDCoefficients(RunMode m, PIDCoefficients c) { velPidf = new PIDFCoefficients(c.p, c.i, c.d, 0); }
    @Override public void setPIDFCoefficients(RunMode m, PIDFCoefficients c) { velPidf = new PIDFCoefficients(c); }
    @Override public void setVelocityPIDFCoefficients(double p, double i, double d, double f) { velPidf = new PIDFCoefficients(p, i, d, f); }
    @Override public void setPositionPIDFCoefficients(double p) { }
    @Override public PIDCoefficients getPIDCoefficients(RunMode m) { return new PIDCoefficients(velPidf.p, velPidf.i, velPidf.d); }
    @Override public PIDFCoefficients getPIDFCoefficients(RunMode m) { return new PIDFCoefficients(velPidf); }
    @Override public void setTargetPositionTolerance(int t) { }
    @Override public int getTargetPositionTolerance() { return 5; }
    @Override public void setTargetPosition(int p) { targetPos = sign() * p; }
    @Override public int getTargetPosition() { return sign() * targetPos; }
    @Override public boolean isBusy() { return false; }
    @Override public MotorConfigurationType getMotorType() {
        MotorConfigurationType t = new MotorConfigurationType();
        t.setTicksPerRev(spec.ticksPerRev); t.setMaxRPM(spec.freeRpm); t.setGearing(spec.ticksPerRev / 28); return t;
    }
    @Override public void setMotorType(MotorConfigurationType t) { }
    @Override public DcMotorController getController() { return null; }
    @Override public int getPortNumber() { return port; }
    @Override public Manufacturer getManufacturer() { return Manufacturer.GoBilda; }
    @Override public String getDeviceName() { return "Pretend motor"; }
    @Override public String getConnectionInfo() { return "pretend hub; port " + port; }
    @Override public int getVersion() { return 1; }
    @Override public void resetDeviceConfigurationForOpMode() { }
    @Override public void close() { }
}
