package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.checks.*;
import static tests.Tele.*;
public final class RoundTrace { public static void main(String[] a) { int seed = Integer.parseInt(a[0]), k = seed % 4; Taps.begin(seed); p.ballJoules = 1.5; Taps.fill(4); Taps.cross(); Taps.until("READY", 12);
  for (int i = 0; i < k; i++) { Taps.cross(); Taps.until("OPEN", 3); Taps.until("READY|IDLE", 25); m.run(0.4, null); }
  m.stop(); m = new Match(p); m.init(new OneBallButtons(), 0.5, null); m.start(); m.run(0.5, null); Taps.cross(); String[] last = {""}; int[] n = {p.shot}; double[] tapped = {0}; double end = m.time() + 40; double t0 = m.time();
  while (m.time() < end) { m.run(0.005, null); String s = Taps.step(); if (!s.equals(last[0]) || p.shot != n[0]) System.out.println(f("%.2f %s in it %d, shot %d, transfer %.0f %s", m.time() - t0, s, p.onBoard, p.shot, p.transfer.real(), p.chain.stream().map(c -> f("%.1f", c[0])).collect(java.util.stream.Collectors.joining(" ")))); last[0] = s; n[0] = p.shot; if (s.equals("READY") && m.time() > tapped[0] + 2.5) { tapped[0] = m.time(); Taps.cross(); } if (s.equals("IDLE")) break; } System.exit(0); } }
