package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Settings;

import java.util.List;

/** The main wheel, the back roller if it has its own motor, the hood if there is one, and the shot counter. */
public final class Shooter {
    private final Flywheel wheel;
    private final Flywheel backRoller;      // null if the robot doesn't have a separate one
    private final Servo hood;               // null if the robot doesn't have one
    private final ShotCounter shots = new ShotCounter();
    private double hoodPosition = -1;
    private double rollerLost;

    public Shooter(HardwareMap hardwareMap, List<String> problems) {
        Motor main = new Motor(hardwareMap, Settings.Names.SHOOTER, Settings.Names.SHOOTER_REVERSED, true, problems);
        Motor helper = Settings.Names.SHOOTER_HELPER.isEmpty() ? null
                : new Motor(hardwareMap, Settings.Names.SHOOTER_HELPER, Settings.Names.SHOOTER_HELPER_REVERSED, true, problems);
        wheel = new Flywheel(main, helper);

        backRoller = Settings.Names.BACK_ROLLER.isEmpty() ? null : new Flywheel(
                new Motor(hardwareMap, Settings.Names.BACK_ROLLER, Settings.Names.BACK_ROLLER_REVERSED, true, problems), null);

        String hoodName = Settings.Names.HOOD_SERVO;
        hood = hoodName.isEmpty() ? null : hardwareMap.tryGet(Servo.class, hoodName);
        if (hood == null && !hoodName.isEmpty()) problems.add("No servo called \"" + hoodName + "\"");
    }

    /** Wheel speed in RPM. 0 turns it off. */
    public void setTarget(double rpm) {
        wheel.setTarget(rpm);
        if (backRoller != null) backRoller.setTarget(rpm * Settings.Shooter.BACK_ROLLER_RATIO);
    }

    public void setHood(double position) {
        position = Math.max(0, Math.min(1, position));
        if (hood == null || Math.abs(position - hoodPosition) < 0.002) return;
        hood.setPosition(position);
        hoodPosition = position;
    }

    /**
     * Call once per loop. Returns true when a ball just went through.
     *
     * @param feeding  true while the transfer is pushing balls in (and for a moment after). Only then can it count.
     * @param mayLearn false when balls might go through that it isn't counting. Then it doesn't change its trim.
     */
    public boolean update(double dt, double batteryVolts, boolean feeding, boolean mayLearn) {
        wheel.update(dt, batteryVolts);
        boolean canCount = feeding && wheel.getTarget() > 50 && !wheel.isEncoderDead();
        double bite = biteAt(wheel.getTarget());
        boolean shot = shots.update(wheel.getLostRpm(), canCount, dt, bite);
        if (mayLearn) wheel.learnTrim(shots.getForgiven());
        if (shot) wheel.ballWentThrough(bite);

        if (backRoller != null) {
            backRoller.update(dt, batteryVolts);
            // Nothing tells the roller's balls apart from its mistakes, so it only learns between shots.
            if (!feeding && mayLearn) backRoller.learnTrim(backRoller.getLostRpm() - rollerLost);
            rollerLost = backRoller.getLostRpm();
        }
        return shot;
    }

    /**
     * How many RPM one ball takes at this wheel speed. The ball has to get up to the wheel's speed, so twice as fast costs
     * the wheel twice as much. Never less than 35, because the hub's reading jumps around by 43.
     */
    private static double biteAt(double rpm) {
        return Math.max(35, Settings.Counting.RPM_PER_BALL * rpm / Math.max(500, Settings.Counting.AT_RPM));
    }

    public boolean isReady() {
        return wheel.isReady() && (backRoller == null || backRoller.isReady());
    }

    public Flywheel getWheel() {
        return wheel;
    }

    public ShotCounter getShotCounter() {
        return shots;
    }
}
