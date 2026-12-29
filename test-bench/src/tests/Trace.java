package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.opmodes.*;
import org.firstinspires.ftc.teamcode.robot.*;
import java.lang.reflect.*;
/** Prints every loop of the garden auto between two times. */
public final class Trace {
    public static void main(String[] a) throws Exception {
        MatchMemory.forget(); PretendRobot r = new PretendRobot(3); Match m = new Match(r); r.setAlliance(true); r.onBoard = 4; r.place(-13, -61.4, 90);
        for (int i = 0; i < 4; i++) r.floor.add(new double[]{-60 + i * 3, -69});
        MainAuto op = new MainAuto(); m.init(op, 0.5, null); for (int i = 0; i < 3; i++) m.tap(g -> g.dpad_up = true, g -> g.dpad_up = false);
        Field f = MainAuto.class.getDeclaredField("robot"); f.setAccessible(true); Robot rob = (Robot) f.get(op); double from = Double.parseDouble(a[0]), to = Double.parseDouble(a[1]);
        m.start(); m.run(to, t -> { if (t > from) System.out.printf("%.3f true %.0f est %.0f hub %.0f target %.0f power %.2f trim %.2f volts %.1f miss %.0f board %d/%d shots %d/%d %s %s%n", t, r.wheelRpm(), rob.now.wheelRpm, rob.now.wheelRawRpm, rob.now.wheelTargetRpm, rob.now.shooterPower, rob.shooter.getWheel().getTrim(), rob.now.batteryVolts, rob.shooter.getShotCounter().getMissing(), rob.balls.getOnBoard(), r.onBoard, rob.balls.getShots(), r.shot, rob.shooting.getState(), rob.didShoot() ? "SHOT" : ""); });
    }
}
