package bench;
import java.util.*;
/**
 * A pretend mecanum robot: 13 kg, four 96 mm wheels. The motors push, the wheels rub, the walls stop it.
 * x, y in inches, h in radians, all true (what a perfect camera would see).
 */
public final class Chassis implements World.Thing {
    public double x, y, h, vf, vl, w;                    // true pose; speed forward, left (in/s), turning (rad/s)
    public double mass = 13, turnInertia = 0.45;         // kg, kg*m^2
    static final double R = 0.048, K = 0.36;             // wheel radius (m), half length + half width (m)
    static final double IN = 0.0254;
    public double stick = 0.5, rubNm = 0.09;
    /** Chosen so the top speeds come out like the real robot's: 65.5 inches per second forward, 46 sideways. */
    public double sideDrag = 41, forwardDrag = 18.7;
    public final Wheel[] wheels = { new Wheel(1, -1, -1), new Wheel(1, 1, -1), new Wheel(1, 1, 1), new Wheel(1, -1, 1) }; // LF LB RF RB
    public final List<Runnable> watchers = new ArrayList<>();
    public double wall = 70.4, half = 9;
    public double shoveX, shoveY;                        // newtons, someone pushing us
    public boolean touchedWall; public double blockY = 1e9, blockX = -1e9;     // somebody parked in the way
    public double distanceDriven;

    public final class Wheel implements FakeMotor.Load {
        final double f, l, t; double angle, torque;
        Wheel(double f, double l, double t) { this.f = f; this.l = l; this.t = t; }
        @Override public double step(double tq, double dt) { torque = tq; angle += speed() * dt; return speed(); }
        @Override public double angle() { return angle; }
        @Override public double speed() { return (f * vf * IN + l * vl * IN + t * w * K) / R; }
    }
    public double fieldVx() { return vf * Math.cos(h) - vl * Math.sin(h); }
    public double fieldVy() { return vf * Math.sin(h) + vl * Math.cos(h); }
    public double speed() { return Math.hypot(vf, vl); }

    /** something solid is in the way */ public boolean stuck;
    @Override public void step(double dt) {
        if (stuck) { vf = vl = w = 0; for (Runnable r : watchers) r.run(); return; }
        double ff = 0, fl = 0, m = 0;
        for (Wheel q : wheels) {
            double s = q.speed(), rub = rubNm * Math.max(-1, Math.min(1, s / stick));
            double force = (q.torque - rub) / R;
            double grip = mass * 9.8 / 4 * 0.9; force = Math.max(-grip, Math.min(grip, force));
            ff += q.f * force; fl += q.l * force * 0.85; m += q.t * force * K;
        }
        ff += shoveX * Math.cos(h) + shoveY * Math.sin(h); fl += -shoveX * Math.sin(h) + shoveY * Math.cos(h);
        ff -= forwardDrag * vf * IN; fl -= sideDrag * vl * IN; m -= 0.35 * w;
        double af = ff / mass / IN + w * vl, al = fl / mass / IN - w * vf;
        vf += af * dt; vl += al * dt; w += m / turnInertia * dt;
        double nx = x + fieldVx() * dt, ny = y + fieldVy() * dt; h += w * dt;
        double reach = half * (Math.abs(Math.cos(h)) + Math.abs(Math.sin(h)));
        double lim = wall - reach; touchedWall = false;
        double fvx = fieldVx(), fvy = fieldVy();
        if (Math.abs(nx) >= lim - 0.01) { touchedWall = true; if (Math.abs(nx) > lim) { nx = Math.signum(nx) * lim; if (fvx * nx > 0) fvx = 0; } }
        if (Math.abs(ny) >= lim - 0.01) { touchedWall = true; if (Math.abs(ny) > lim) { ny = Math.signum(ny) * lim; if (fvy * ny > 0) fvy = 0; } }
        if (ny > blockY) { ny = Math.max(y, blockY) > blockY ? y : blockY; if (fvy > 0) fvy = 0; } if (nx < blockX) { nx = Math.min(x, blockX) < blockX ? x : blockX; if (fvx < 0) fvx = 0; }
        vf = fvx * Math.cos(h) + fvy * Math.sin(h); vl = -fvx * Math.sin(h) + fvy * Math.cos(h);
        distanceDriven += Math.hypot(nx - x, ny - y); x = nx; y = ny;
        for (Runnable r : watchers) r.run();
    }
}
