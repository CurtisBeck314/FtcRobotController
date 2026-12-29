package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Settings;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;

/**
 * Turns smart features on and off from the gamepad, without touching the code.
 * Hold BACK. D-pad up and down picks one, D-pad right flips it.
 *
 * It finds every on/off switch in Settings.Switches by itself, so a new switch shows up here
 * as soon as you add it there. Changes last until the robot is turned off.
 */
public final class SwitchMenu {
    private final List<Field> switches = new ArrayList<>();
    private int picked;

    public SwitchMenu() {
        for (Field field : Settings.Switches.class.getFields()) {
            // COMPETITION only works when it's typed in the code, because the robot reads it when it turns on.
            if (field.getType() == boolean.class && !field.getName().equals("COMPETITION")) switches.add(field);
        }
    }

    /** Call once per loop with the D-pad presses. */
    public void update(boolean up, boolean down, boolean flip) {
        if (switches.isEmpty()) return;
        if (up) picked = (picked + switches.size() - 1) % switches.size();
        if (down) picked = (picked + 1) % switches.size();
        if (flip) {
            Field field = switches.get(picked);
            try {
                field.setBoolean(null, !field.getBoolean(null));
            } catch (IllegalAccessException e) {
                // Can't happen, because they're all public. Nothing to do if it does.
            }
        }
    }

    public void show(Telemetry telemetry) {
        telemetry.addLine("SWITCHES: hold BACK, then D-pad up/down to pick, right to flip");
        for (int i = 0; i < switches.size(); i++) {
            Field field = switches.get(i);
            String value;
            try {
                value = field.getBoolean(null) ? "ON" : "off";
            } catch (IllegalAccessException e) {
                value = "?";
            }
            telemetry.addLine((i == picked ? "> " : "   ") + field.getName() + ": " + value);
        }
    }

    /** The switches that are off right now, so nobody forgets. Blank if everything is like it normally is. */
    public String whatsOff() {
        StringBuilder off = new StringBuilder();
        for (Field field : switches) {
            String name = field.getName();
            if (name.equals("FIELD_STEERING") || name.equals("SPIT_EXTRAS")) continue;      // these are normally off
            try {
                if (!field.getBoolean(null)) off.append(off.length() > 0 ? ", " : "").append(name);
            } catch (IllegalAccessException e) {
                // Same as above.
            }
        }
        return off.toString();
    }
}
