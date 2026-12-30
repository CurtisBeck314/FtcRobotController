package tests;
import org.firstinspires.ftc.teamcode.simple.*; import org.firstinspires.ftc.teamcode.robot.MatchMemory;
import static tests.Tele.*; import bench.*;
/** Simple Auto from its spot, with different batteries. "./java.sh tests.SimpleHits". */
public final class SimpleHits { public static void main(String[] a) { for (double volts : new double[]{12, 12.5, 13, 13.6}) { int in = 0, shot = 0; double[] rpm = new double[4], up = new double[4];
  for (int i = 0; i < 20; i++) { MatchMemory.forget(); p = newRobot(700 + i); p.world.battery.restVolts = volts; p.place(-12.75, -61, 90); p.onBoard = 4; m = new Match(p); SimpleAuto q = new SimpleAuto(); m.init(q, 0.5, null); m.start(); m.run(12, null); m.stop(); in += p.hits; shot += p.shot;
    for (int k = 0; k < Math.min(4, p.shots.size()); k++) { rpm[k] += p.shots.get(k)[1] / 20; up[k] += p.shots.get(k)[3] / 20; } }
  System.out.printf("%.1f V: %d shot, %d in. Wheel %.0f %.0f %.0f %.0f, up %.1f %.1f %.1f %.1f%n", volts, shot, in, rpm[0], rpm[1], rpm[2], rpm[3], up[0], up[1], up[2], up[3]); } } }
