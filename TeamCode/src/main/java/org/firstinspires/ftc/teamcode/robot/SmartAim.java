package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.aim.AimResult;
import org.firstinspires.ftc.teamcode.aim.AimSettings;
import org.firstinspires.ftc.teamcode.aim.Aimer;
import org.firstinspires.ftc.teamcode.shared.ShotPlan;
import org.firstinspires.ftc.teamcode.shared.Snapshot;

/**
 * The smart way to aim. All the math is in the aim folder. It flies a pretend ball every loop to see
 * where it would land, fixes the aim, and works out the chance that a ball fed right now goes in.
 *
 * This class only connects it to the rest of the robot. Its numbers are in aim/AimSettings.java.
 * Switches.SMART_AIM = false goes back to SimpleAim and its distance table.
 */
public final class SmartAim {
    private final Aimer aimer;
    private boolean sure;

    public SmartAim() {
        copyFromSettings();
        aimer = new Aimer();        // works out its shot table, which takes a moment
    }

    /** Works out the shot table again. "8 Shot Tuner" calls this after it changes the numbers. */
    public void rebuild() {
        copyFromSettings();
        aimer.rebuild();
    }

    /** Fills in the plan. Returns false if there's no shot from here, and plan.reason says why. */
    public boolean solve(Snapshot now, ShotPlan plan, Turret turret) {
        copyFromSettings();
        AimSettings.turretMin = turret.getMin();
        AimSettings.turretMax = turret.getMax();
        aimer.trimSpeed = Settings.Shooter.SPEED_TRIM;
        aimer.trimTurret = Math.toRadians(Settings.Turret.TRIM_DEGREES);
        AimResult aim = aimer.solve(now);
        plan.reason = aim.why;
        if (!aim.possible) {
            sure = false;
            return false;
        }
        // Turret works out the part it can't reach. With no turret, keep the simple aim's angle, which is steadier to
        // turn a whole robot to.
        if (turret.canTurn()) plan.turretAngle = aim.turretAngle + aim.turnRobot;
        plan.turretRate = aim.turretRate;
        plan.wheelRpm = aim.wheelRpm;
        plan.distance = aim.distance;
        plan.chance = aim.chance;
        // Once we're sure, allow a bit less, so a chance that wobbles around the line doesn't stop and start the feeder.
        sure = aim.chance >= AimSettings.fireChance - (sure ? 0.10 : 0);
        plan.confident = sure;
        return true;
    }

    /** These numbers live in Settings, so there's only one place to change them. */
    private static void copyFromSettings() {
        AimSettings.turretForward = Settings.Turret.FORWARD_INCHES;
        AimSettings.turretLeft = Settings.Turret.LEFT_INCHES;
        AimSettings.wheelMaxRpm = Settings.Shooter.MAX_RPM;
        if (Settings.Shooter.COAST > 0) AimSettings.wheelFall = Settings.Shooter.COAST;
    }
}
