package bench;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/** A pretend REV hub: counts how long each command takes and hands out saved ("bulk") readings. */
public final class FakeHub {
    /** Seconds each command takes. A Control Hub needs about 2 ms, an I2C sensor read a bit more. */
    public static double COMMAND_SECONDS = 0.002;
    public static double I2C_SECONDS = 0.0035;

    public final World world;
    public final List<FakeMotor> motors = new ArrayList<>();
    public String caching = "OFF";
    /** Volts on the analog sockets. */ public final double[] analog = new double[4]; public boolean isControlHub;
    public int bulkReads = 0, commands = 0;
    private boolean fresh = false;
    private final Map<FakeMotor, double[]> cache = new HashMap<>();

    public FakeHub(World world) { this.world = world; }

    // ---- FUZZ: behaves like LynxRespondable.awaitAndRetransmit when the hub goes quiet
    public double silentUntil = -1, silentFrom = -1; public boolean notResponding = false; public int lost = 0; public boolean bulkFails = false;
    public void silence(double seconds) { silentFrom = world.t; silentUntil = world.t + seconds; }
    public boolean silent() { return world.t < silentUntil; }
    public boolean failsafe() { return silent() && world.t - silentFrom > 2.5; }
    /** Sends one message. True if the hub got it. answered says if the code heard back. */
    public boolean answered = true;
    boolean send(double seconds) {
        commands++;
        if (!silent()) {
            if (notResponding) { notResponding = false; answered = false; world.advance(0.0003); return true; }
            answered = true; world.advance(seconds); return true;
        }
        if (notResponding) { answered = false; lost++; world.advance(0.0003); return false; }
        double sent = world.t;
        for (int i = 1; i <= 2; i++) { world.advance(sent + 0.1 * i - world.t); if (!silent()) { answered = true; world.advance(seconds); return true; } }
        world.advance(sent + 0.25 - world.t); notResponding = true; answered = false; lost++; return false;
    }
    public boolean command() { return send(COMMAND_SECONDS); }
    public boolean i2c() { return send(I2C_SECONDS) && answered; }
    public void clear() { fresh = false; }
    public boolean bulk() {
        boolean ok = send(0) && answered;
        if (ok) { fresh = false; read(); } else { for (FakeMotor m : motors) { double[] c = cache.computeIfAbsent(m, k -> new double[2]); c[0] = 0; c[1] = 0; } fresh = true; }
        return ok;
    }

    /** Any encoder read. With caching on, the first read fetches everything and the rest are free. */
    void read() {
        if (caching.equals("MANUAL") && fresh) return;
        if (silent()) { bulk(); return; }
        world.advance(COMMAND_SECONDS / 2);
        for (FakeMotor m : motors) {
            double[] c = cache.computeIfAbsent(m, k -> new double[2]);
            c[0] = Math.floor(m.rawTicks()); c[1] = m.hubVelocity;
        }
        world.advance(COMMAND_SECONDS / 2);
        bulkReads++; fresh = true;
    }
    double cachedPos(FakeMotor m) { return cache.get(m)[0]; }
    double cachedVel(FakeMotor m) { return cache.get(m)[1]; }
}
