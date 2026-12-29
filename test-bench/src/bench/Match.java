package bench;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import java.lang.reflect.Proxy;
import java.util.*;
import java.util.function.*;

/** Runs a real OpMode on the pretend robot, the way the Driver Station does. */
public final class Match {
    public final PretendRobot robot; public OpMode op;
    public final Gamepad pad1 = new Gamepad(), pad2 = new Gamepad();   // what the driver's fingers are doing
    public List<String> screen = new ArrayList<>(); private List<String> writing = new ArrayList<>();
    public final List<Double> loopMs = new ArrayList<>();
    public double startedAt; public static double thinking = 0.0008;

    public Match(PretendRobot robot) { this.robot = robot; }

    private Telemetry telemetry() {
        return (Telemetry) Proxy.newProxyInstance(Match.class.getClassLoader(), new Class[]{Telemetry.class}, (p, m, a) -> {
            if (m.getName().equals("addLine") && a != null) writing.add(String.valueOf(a[0]));
            if (m.getName().equals("addData")) writing.add(a[0] + ": " + (a.length > 2 ? String.format(Locale.US, (String) a[1], (Object[]) a[2]) : a[1]));
            if (m.getName().equals("update")) { flush(); return true; }
            if (m.getReturnType() == boolean.class) return true;
            if (m.getReturnType() == int.class) return 100;
            return null;
        });
    }
    private void flush() { if (!writing.isEmpty()) { screen = writing; writing = new ArrayList<>(); } }
    private void pads() { op.gamepad1.copy(pad1); op.gamepad2.copy(pad2); }
    public boolean says(String text) { for (String s : screen) if (s.contains(text)) return true; return false; }

    public void init(OpMode mode, double seconds, Runnable during) {
        op = mode; op.hardwareMap = robot.map; op.telemetry = telemetry(); op.gamepad1 = new Gamepad(); op.gamepad2 = new Gamepad();
        robot.mustBeStill = true; for (FakeHub h : new FakeHub[]{robot.hub, robot.hub2}) { h.caching = "OFF"; h.clear(); }     // the SDK does this between programs
        op.init(); flush();
        double end = robot.world.t + seconds; if (during != null) during.run();
        while (robot.world.t < end) { pads(); op.init_loop(); flush(); robot.world.advance(0.02); }
    }
    /** Press and let go during INIT. */
    public void tap(Consumer<Gamepad> down, Consumer<Gamepad> up) { down.accept(pad1); for (int i = 0; i < 4; i++) { pads(); op.init_loop(); flush(); robot.world.advance(0.02); } up.accept(pad1); for (int i = 0; i < 4; i++) { pads(); op.init_loop(); flush(); robot.world.advance(0.02); } }

    public void start() { robot.mustBeStill = false; pads(); op.start(); startedAt = robot.world.t; }
    public double time() { return robot.world.t - startedAt; }

    /** Runs loop() until the time is up. The driver gets to look at the field and move the sticks before each loop. */
    public void run(double seconds, DoubleConsumer driver) {
        double end = robot.world.t + seconds;
        while (robot.world.t < end - 1e-9) {
            if (driver != null) driver.accept(time());
            double before = robot.world.t; pads(); op.loop(); flush();
            robot.world.advance(thinking);     // thinking time
            loopMs.add((robot.world.t - before) * 1000);
        }
    }
    /** Runs until something happens, or gives up. */
    public void runUntil(double longest, java.util.function.BooleanSupplier happened) { double end = robot.world.t + longest; while (robot.world.t < end && !happened.getAsBoolean()) run(0.02, null); }
    public void stop() { op.stop(); robot.mustBeStill = true; }
    public double averageLoop() { return loopMs.stream().mapToDouble(d -> d).average().orElse(0); }
    public double worstLoop() { return loopMs.stream().mapToDouble(d -> d).max().orElse(0); }
}
