package bench;

import java.util.ArrayList;
import java.util.List;

/** Pretend time and pretend physics. Everything moves forward together in half-millisecond steps. */
public final class World {
    public static final double STEP = 0.0005;

    public interface Thing { void step(double dt); }

    /** The world whose clock the robot code sees. */
    public static World current;
    public static long nanos() { return current == null ? System.nanoTime() : (long) (current.t * 1e9) + 1_000_000_000L; }

    public double t = 0;
    public final List<Thing> things = new ArrayList<>();
    public final Battery battery = new Battery();

    /** Moves the whole pretend world forward. Talking to a hub costs time, so hub calls end up here too. */
    public void advance(double seconds) {
        carry += seconds;
        while (carry >= STEP) {
            carry -= STEP;
            t += STEP;
            battery.amps = 0;
            for (int i = 0; i < things.size(); i++) things.get(i).step(STEP);
            battery.step(STEP);
        }
    }
    private double carry = 0;

    /** A 12 V battery that sags when motors pull current. */
    public static final class Battery {
        public double restVolts = 13.0;
        public double ohms = Double.parseDouble(System.getProperty("ohms", "0.10"));       // battery + fuse + wires
        public double baseAmps = 1.0;    // hubs and sensors
        public double amps = 0;          // summed by the motors each step
        public double volts = 13.0;
        void step(double dt) {
            double v = restVolts - ohms * (amps + baseAmps);
            volts += (Math.max(6, v) - volts) * Math.min(1, dt / 0.002);
        }
    }
}
