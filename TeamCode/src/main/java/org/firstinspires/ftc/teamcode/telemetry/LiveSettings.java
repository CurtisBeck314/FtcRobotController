package org.firstinspires.ftc.teamcode.telemetry;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.aim.AimSettings;
import org.firstinspires.ftc.teamcode.robot.Measured;

import java.lang.reflect.Array;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.math.BigDecimal;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Lets you change the numbers in Settings.java and aim/AimSettings.java from the laptop while the
 * robot is running. The ones from AimSettings are in the group "Aim".
 *
 * Open http://192.168.43.1:8080/live/tune (or http://localhost:8080/live/tune with the cable).
 *
 * It finds every setting by itself. When you add a new "public static" number to a group in
 * Settings.java, it shows up on the page. You never need to change this file.
 *
 * GOOD TO KNOW
 *   - A change lasts until the robot is turned off or gets new code. Then Settings.java wins
 *     again. "Restart Robot" in the menu is NOT enough, because the app itself keeps running.
 *     So when you find a good number, type it into the code too. The page lists what changed.
 *   - It works during a program, as long as the program reads Settings.Shooter.KP each time
 *     around the loop and doesn't keep its own copy.
 *   - It is off whenever live view is off.
 */
final class LiveSettings {

    /** One thing that can be changed: a setting, or one number inside a list such as STRAIGHT[0]. */
    static final class Item {
        final String group;
        final String name;
        private final Object holder;   // the list it is in, or null when it is a plain setting
        private final int spot;        // which one in that list
        private final Field field;

        Item(String group, String name, Field field, Object holder, int spot) {
            this.group = group;
            this.name = name;
            this.field = field;
            this.holder = holder;
            this.spot = spot;
        }

        String fullName() {
            return group + "." + name;
        }

        /** Which kind of thing it holds: double, int, boolean or String. */
        Class<?> kind() {
            return holder == null ? field.getType() : holder.getClass().getComponentType();
        }

        String value() {
            try {
                Object value = holder == null ? field.get(null) : Array.get(holder, spot);
                if (kind() != double.class) return String.valueOf(value);
                // Java writes 0.0009 as 9.0E-4. This writes it the normal way.
                return new BigDecimal(value.toString()).stripTrailingZeros().toPlainString();
            } catch (IllegalAccessException | NumberFormatException e) {
                return "?";
            }
        }

        /** Puts in the new value. Complains in plain words if it doesn't fit. */
        void set(String text) {
            Object value = read(text);
            try {
                if (holder == null) field.set(null, value);
                else Array.set(holder, spot, value);
            } catch (IllegalAccessException e) {
                throw new IllegalArgumentException(fullName() + " can't be changed.");
            }
        }

        private Object read(String text) {
            Class<?> kind = kind();
            if (text == null) throw new IllegalArgumentException("There was no new value.");
            if (kind == String.class) return text;
            String word = text.trim();
            if (kind == boolean.class) {
                if (word.equals("true")) return true;
                if (word.equals("false")) return false;
                throw new IllegalArgumentException(name + " needs true or false, not " + word);
            }
            try {
                if (kind == int.class) return Integer.parseInt(word);
                double number = Double.parseDouble(word);
                if (!Double.isNaN(number) && !Double.isInfinite(number)) return number;
            } catch (NumberFormatException ignored) {
                // falls through to the message below
            }
            throw new IllegalArgumentException(name + " needs a "
                    + (kind == int.class ? "whole " : "") + "number, not " + word);
        }
    }

    /**
     * What every setting was when the robot turned on, so the page can show what changed.
     * It is static because the app can build its web pages twice without turning off, and the
     * second time some settings may already be different from Settings.java.
     */
    private static final Map<String, String> START = new HashMap<>();

    static {
        Measured.rememberCode(); // it needs the same thing, before anybody changes a number here
        for (Item item : find()) START.put(item.fullName(), item.value());
    }

    /** Looks through every group in Settings.java and lists what can be changed. */
    private static List<Item> find() {
        List<Item> items = new ArrayList<>();
        Class<?> settings = Settings.class;
        List<Class<?>> groups = new ArrayList<>(Arrays.asList(settings.getDeclaredClasses()));
        Collections.sort(groups, (a, b) -> a.getSimpleName().compareTo(b.getSimpleName()));
        groups.add(0, settings); // settings that aren't in any group
        groups.add(AimSettings.class);
        for (Class<?> group : groups) {
            String groupName = group == AimSettings.class ? "Aim" : group.getSimpleName();
            for (Field field : group.getDeclaredFields()) {
                int how = field.getModifiers();
                if (!Modifier.isPublic(how) || !Modifier.isStatic(how)) continue;
                try {
                    add(items, groupName, field.getName(), field, null, 0);
                } catch (IllegalAccessException | RuntimeException ignored) {
                    // One odd setting shouldn't hide all the others.
                }
            }
        }
        return items;
    }

    private static void add(List<Item> items, String group, String name, Field field,
                            Object holder, int spot) throws IllegalAccessException {
        Class<?> kind = holder == null ? field.getType() : holder.getClass().getComponentType();
        if (kind == double.class || kind == int.class || kind == boolean.class || kind == String.class) {
            // "final" settings can't change, but the numbers inside a final list can.
            if (holder != null || !Modifier.isFinal(field.getModifiers())) {
                items.add(new Item(group, name, field, holder, spot));
            }
        } else if (kind.isArray()) {
            Object list = holder == null ? field.get(null) : Array.get(holder, spot);
            for (int i = 0; list != null && i < Array.getLength(list); i++) {
                add(items, group, name + "[" + i + "]", field, list, i);
            }
        }
    }

    /** Changes one setting and says what happened. */
    StringBuilder set(String group, String name, String value) {
        for (Item item : find()) {
            if (!item.group.equals(group) || !item.name.equals(name)) continue;
            String was = item.value();
            item.set(value);
            StringBuilder text = new StringBuilder(200);
            text.append("{\"group\":");
            TextTools.addJsonWords(text, group);
            text.append(",\"name\":");
            TextTools.addJsonWords(text, name);
            text.append(",\"was\":");
            TextTools.addJsonWords(text, was);
            text.append(",\"now\":");
            TextTools.addJsonWords(text, item.value()); // read back, so it's what the robot has
            return text.append('}');
        }
        throw new IllegalArgumentException("There is no setting called " + group + "." + name);
    }

    /** Every setting, as the page wants it. */
    StringBuilder list() {
        List<Item> items = find();
        StringBuilder text = new StringBuilder(16384);
        text.append("{\"settings\":[");
        for (int i = 0; i < items.size(); i++) {
            Item item = items.get(i);
            text.append(i == 0 ? "{\"group\":" : ",{\"group\":");
            TextTools.addJsonWords(text, item.group);
            text.append(",\"name\":");
            TextTools.addJsonWords(text, item.name);
            text.append(",\"kind\":");
            TextTools.addJsonWords(text, item.kind().getSimpleName());
            text.append(",\"value\":");
            TextTools.addJsonWords(text, item.value());
            text.append(",\"start\":");
            TextTools.addJsonWords(text, START.get(item.fullName()));
            text.append('}');
        }
        return text.append("]}");
    }
}
