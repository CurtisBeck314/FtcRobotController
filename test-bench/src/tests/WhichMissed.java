package tests;
import bench.*; import org.firstinspires.ftc.teamcode.Settings; import org.firstinspires.ftc.teamcode.robot.*; import java.util.*;
/** Which balls does the big program miss, and what was the intake doing? java.sh tests.WhichMissed */
public final class WhichMissed { public static void main(String[] a) { Tele.scene(28, true, -30, -50, 90, 0); PretendRobot p = Tele.p; Match m = Tele.m; Robot r = Tele.r; Random rnd = PretendRobot.random(8); double[] next = {1, 0, 0}; double[] goal = {20, -50}; Tele.press(b -> m.pad1.b = b); Tele.press(b -> m.pad1.right_bumper = b);
  double[] was = {0, 0, 0, 0, 0}; String[] last = {""}; double[] inSince = {0}; 
  m.run(115, t -> { if (Math.hypot(goal[0] - p.chassis.x, goal[1] - p.chassis.y) < 8) { goal[0] = -(Math.signum(goal[0])) * (15 + 25 * rnd.nextDouble()); goal[1] = -60 + 18 * rnd.nextDouble(); }
    double d = Math.atan2(goal[1] - p.chassis.y, goal[0] - p.chassis.x) - p.chassis.h; m.driveY((-0.35 * Math.cos(d))); m.driveX((-0.4 * Math.sin(d)));
    if (t > next[0]) { p.floor.clear(); p.floor.add(new double[]{p.chassis.x + 10 * Math.cos(p.chassis.h), p.chassis.y + 10 * Math.sin(p.chassis.h)}); next[0] = t + 0.4 + 1.2 * rnd.nextDouble(); }
    String st = r.intake.getState() + "/" + r.transfer.getState(); if (!st.equals(last[0])) { if (r.intake.getState() == Intake.State.IN && !last[0].startsWith("IN")) inSince[0] = t; last[0] = st; }
    int err = (p.pickedUp - r.balls.getTakenIn()); if (p.pickedUp != was[0]) { was[1] = t; } if (p.pickedUp != was[0] || r.balls.getTakenIn() != was[2]) { if (t > was[4] - 1) System.out.printf("%.2f real %d counted %d (behind %d)  on board %d/%d  %s, intake on for %.2f, bump %.2f push %.2f transfer %.2f%n", t, p.pickedUp, r.balls.getTakenIn(), err, p.onBoard, r.balls.getOnBoard(), st, t - inSince[0], r.intake.getBump(), r.intake.getPush(), r.transfer.getPower()); } was[0] = p.pickedUp; was[2] = r.balls.getTakenIn(); }); } }
