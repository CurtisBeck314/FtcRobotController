package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Settings;

import java.util.List;

/**
 * Carries balls from the intake up into the shooter. The trigger sits between this and the wheel, so PICKUP is only for
 * when it's closed, and FEED is only for when it's open. Robot.act() takes care of that.
 */
public final class Transfer {
    public enum State { OFF, PICKUP, FEED, OUT }

    private final Motor motor;
    private State state = State.OFF;

    public Transfer(HardwareMap hardwareMap, List<String> problems) {
        motor = new Motor(hardwareMap, Settings.Names.TRANSFER, Settings.Names.TRANSFER_REVERSED, false, problems);
    }

    public void setState(State newState) {
        state = newState;
        switch (state) {
            case OFF:
                motor.setPower(0);
                break;
            case PICKUP:
                motor.setPower(Settings.Transfer.PICKUP_POWER);
                break;
            case FEED:
                motor.setPower(Settings.Transfer.FEED_POWER);
                break;
            case OUT:
                motor.setPower(Settings.Transfer.OUT_POWER);
                break;
        }
    }

    public State getState() {
        return state;
    }

    public double getPower() {
        return motor.getPower();
    }

    public double getAmps() {
        return motor.getAmps();
    }

    public double getSpeed() {
        return motor.getTicksPerSecond();
    }
}
