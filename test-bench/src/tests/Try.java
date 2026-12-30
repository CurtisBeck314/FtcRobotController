package tests;
import bench.*;
import org.firstinspires.ftc.teamcode.opmodes.*;
import org.firstinspires.ftc.teamcode.robot.*;

/** Watch one autonomous go by, printing what happens. */
public final class Try {
    /** The four yellow balls along the wall in our corner. */
    static void garden(PretendRobot r, boolean red) { for (int i = 0; i < 4; i++) { double gx = -60 + i * 3, gy = -69; r.floor.add(new double[]{red ? gx : -gx, red ? gy : -gy}); } }
    /** What the drive team does during INIT. */
    static void choose(Match m, MainAuto auto, boolean red, int plan) {
        m.init(auto, 0.5, null);
        if (red) m.tap(g -> g.b = true, g -> g.b = false); else m.tap(g -> g.x = true, g -> g.x = false);
        for (int i = 0; i < 5; i++) m.tap(g -> g.dpad_down = true, g -> g.dpad_down = false);
        for (int i = 0; i < plan; i++) m.tap(g -> g.dpad_up = true, g -> g.dpad_up = false);
    }
    public static void main(String[] a) {
        boolean blue = a.length > 0 && a[0].equals("blue"); int plan = a.length > 1 ? Integer.parseInt(a[1]) : 2; boolean second = a.length > 2 && a[2].equals("second");
        MatchMemory.forget(); Tele.nameTheTurret();
        PretendRobot r = Tele.newRobot(Integer.getInteger("seed", 3)); Match m = new Match(r);
        r.setAlliance(!blue); r.onBoard = 4;
        double sx = second ? -10.5 : -13, sy = second ? 61.4 : -61.4, sd = second ? -90 : 90;
        r.place(blue ? -sx : sx, blue ? -sy : sy, blue ? sd + 180 : sd);
        if (second) { r.audienceUp = !r.audienceUp; r.weight = 0; }
        garden(r, !blue); choose(m, new MainAuto(), !blue, plan);
        if (second) m.tap(g -> g.y = true, g -> g.y = false);
        for (String s : m.screen) System.out.println("   " + s);
        m.start(); final double[] next = {0}; final String[] last = {""};
        m.run(30, t -> { String mode = m.screen.isEmpty() ? "" : m.screen.get(0); if (t >= next[0] || !mode.equals(last[0])) { last[0] = mode; next[0] = t + 2; System.out.printf("%5.2f %-28s true (%.1f, %.1f, %.0f) wheel %.0f turret %.0f balls %d hits %d tips %d | %s%n", t, mode, r.chassis.x, r.chassis.y, Math.toDegrees(r.chassis.h), r.wheelRpm(), Math.toDegrees(r.turretAngle()), r.onBoard, r.hits, r.tips, m.screen.isEmpty() ? "" : m.screen.get(m.screen.size() - 1)); } });
        m.stop();
        for (double[] s : r.shots) System.out.printf("  shot at %.2f rpm %.0f came in %.1f right, %.1f up: %s%n", s[0] - m.startedAt, s[1], s[2], s[3], s[4] > 0 ? "IN" : "miss");
        System.out.printf("shot %d hits %d tips %d, touching wall %b, loop %.1f avg %.1f worst, commands %d%n", r.shot, r.hits, r.tips, r.chassis.touchedWall, m.averageLoop(), m.worstLoop(), r.hub.commands);
        for (String s : r.broken) System.out.println("  RULE " + s);
    }
}
