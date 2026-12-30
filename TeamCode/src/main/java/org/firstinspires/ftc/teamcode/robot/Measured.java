package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.aim.AimSettings;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileOutputStream;
import java.io.FileReader;
import java.io.IOException;
import java.lang.reflect.Array;
import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * Remembers the numbers the test programs measure, so nobody has to retype them after a battery swap.
 *
 * They're saved in a small text file on the robot. Every program loads it once and puts the numbers
 * into Settings. Two things keep that from being confusing:
 *   - Settings.java always wins if somebody edits it. Each line remembers what Settings.java said
 *     when the number was measured. If the code says something else now, the line is ignored.
 *   - The Driver Station shows how many measured numbers are being used.
 *
 * Still type the good ones into Settings.java when you have a minute, so they're in the code for good.
 * To throw all of them away, run "9 Measured Numbers".
 * If you put a different file on the robot, turn the robot off and on. It only reads the file once.
 */
public final class Measured {
    /** Where the file is on the robot. */
    public static File file = new File("/sdcard/FIRST/biobuzz/measured.txt");

    private static final class Number {
        double value;
        double codeSaid;        // what Settings.java said at the time

        Number(double value, double codeSaid) {
            this.value = value;
            this.codeSaid = codeSaid;
        }
    }

    private static final Map<String, Number> numbers = new TreeMap<>();
    /** What the code itself says for every number, from before anything could change it. */
    private static final Map<String, Double> code = new TreeMap<>();
    private static boolean loaded;
    private static String problem = "";
    private static int dropped;         // saved numbers we ignored because somebody edited Settings.java
    private static boolean typedDirection;      // somebody typed a measured REVERSED into Settings.java
    private static final List<String> doAgain = new ArrayList<>();      // checks that don't count anymore because of that

    private Measured() {
    }

    /** Puts the saved numbers into Settings. Only does something the first time after the robot turns on. */
    public static synchronized void load() {
        if (loaded) return;
        loaded = true;
        rememberCode();
        if (!file.exists()) return;
        try (BufferedReader reader = new BufferedReader(new FileReader(file))) {
            for (String line = reader.readLine(); line != null; line = reader.readLine()) loadLine(line);
            for (String check : doAgain) notChecked(check);
        } catch (IOException e) {
            problem = "Couldn't read the measured numbers. Using Settings.java.";
        }
        // Save it the new way. Or if somebody flips it back in Settings.java later, the old line would win over their edit.
        if (typedDirection && problem.isEmpty()) save();
        if (problem.isEmpty() && numbers.isEmpty() && dropped == 0 && file.length() == 0) {
            problem = "The file of measured numbers is empty. Run the tests again.";
        }
    }

    /** A line looks like: Shooter.KS = 0.412 (code said 0.4). A line that starts with # is only a note. */
    private static void loadLine(String line) {
        if (line.trim().startsWith("#")) return;
        try {
            int equals = line.indexOf('=');
            int bracket = line.indexOf("(code said ");
            if (equals < 0 || bracket < 0) return;
            String name = line.substring(0, equals).trim();
            double value = Double.parseDouble(line.substring(equals + 1, bracket).trim());
            double codeSaid = Double.parseDouble(line.substring(bracket + 11, line.indexOf(')', bracket)).trim());
            double codeNow = codeSays(name);
            if (Math.abs(codeNow - codeSaid) > 1e-6 * Math.max(1, Math.abs(codeSaid))) {
                // Somebody edited Settings.java, so that wins. If they just typed in the measured number, there's nothing to say.
                if (Math.abs(codeNow - value) > 0.01 * Math.abs(value)) {
                    dropped++;
                    // Nobody has tested this direction yet, so the robot can't trust it until the check says GOOD again.
                    if (name.endsWith("POD_REVERSED")) doAgain.add("Position.CHECKED");
                    if (name.equals("Names.TURRET_MOTOR_REVERSED")) doAgain.add("Turret.CHECKED");
                    if (name.startsWith("Names.TURRET_SPIN_") || name.startsWith("Turret.WIRE_")) doAgain.add("Turret.SERVOS_CHECKED");
                    problem = name + " was edited in Settings.java, so it's " + typed(name, codeNow) + " now, not the measured " + typed(name, value)
                            + (dropped > 1 ? " (and " + (dropped - 1) + " more like that)" : "");
                } else if (name.endsWith("_REVERSED")) {
                    numbers.put(name, new Number(codeNow, codeNow));    // keep this one, so we notice if somebody edits it again
                    typedDirection = true;
                }
                return;
            }
            write(name, value);
            numbers.put(name, new Number(value, codeSaid));
        } catch (Exception e) {
            problem = "Skipped a measured number that made no sense: " + line;
        }
    }

    /** This check has to be done again, even if somebody already typed CHECKED = true into Settings.java. */
    private static void notChecked(String name) {
        try {
            write(name, 0);
            numbers.put(name, new Number(0, codeSays(name)));
        } catch (Exception e) {
            problem = "Couldn't change " + name;
        }
    }

    /**
     * Use this number from now on, and save it.
     */
    public static synchronized void set(String name, double value) {
        put(name, value);
        save();
    }

    /** True or false settings are saved as 1 or 0. */
    public static void set(String name, boolean value) {
        set(name, value ? 1 : 0);
    }

    /**
     * Use this number from now on, but don't save it yet. Saving takes a moment, so when there are a lot of numbers,
     * put() them all and then save() once.
     *
     * @param name the way you'd find it in Settings, such as "Shooter.KS" or "Spots.STRAIGHT[0]".
     *             "Aim.launchAngle" means launchAngle in aim/AimSettings.java.
     */
    public static synchronized void put(String name, double value) {
        if (Double.isNaN(value) || Double.isInfinite(value)) return;
        load();
        try {
            Number old = numbers.get(name);
            double codeSaid = old != null ? old.codeSaid : codeSays(name);
            write(name, value);
            numbers.put(name, new Number(read(name), codeSaid));
        } catch (Exception e) {
            problem = "Couldn't set " + name;
        }
    }

    /** What Settings.java says for this one, whatever got measured or changed since. */
    public static synchronized double inCode(String name) {
        try {
            rememberCode();
            return codeSays(name);
        } catch (Exception e) {
            return Double.NaN;
        }
    }

    /** Back to what Settings.java says, for all of them. */
    public static synchronized void forgetAll() {
        load();
        for (Map.Entry<String, Number> each : numbers.entrySet()) {
            try {
                write(each.getKey(), each.getValue().codeSaid);
            } catch (Exception e) {
                problem = "Couldn't put back " + each.getKey();
            }
        }
        numbers.clear();
        problem = "";
        if (file.exists() && !file.delete()) save();
    }

    /** One line for each number, ready to type into Settings.java. */
    public static synchronized List<String> list() {
        List<String> lines = new ArrayList<>();
        for (Map.Entry<String, Number> each : numbers.entrySet()) {
            String name = each.getKey();
            lines.add(name + " = " + typed(name, each.getValue().value) + " (code said " + typed(name, each.getValue().codeSaid) + ")");
        }
        return lines;
    }

    public static synchronized int count() {
        return numbers.size();
    }

    /** What went wrong, or blank. */
    public static String getProblem() {
        return problem;
    }

    /** Writes them all to the file. When this returns, it's safe to turn the robot off. */
    public static synchronized void save() {
        try {
            File folder = file.getParentFile();
            if (folder != null && !folder.exists() && !folder.mkdirs()) throw new IOException("no folder");
            try (FileOutputStream out = new FileOutputStream(file)) {
                // Every digit, because a rounded "code said" wouldn't match the code next time.
                for (Map.Entry<String, Number> each : numbers.entrySet()) {
                    String line = each.getKey() + " = " + each.getValue().value + " (code said " + each.getValue().codeSaid + ")\n";
                    out.write(line.getBytes("UTF-8"));
                }
                out.getFD().sync();     // Android likes to wait before it really writes. Don't let it.
            }
            problem = "";               // whatever was wrong before, the file is good now
        } catch (IOException e) {
            problem = "Couldn't save the measured numbers. They'll work until the robot is turned off.";
        }
    }

    /** The way it's typed in Settings.java. The file says 1 or 0 for the ones that are true or false. */
    private static String typed(String name, double value) {
        try {
            if (find(name).getType() == boolean.class) return value != 0 ? "true" : "false";
        } catch (Exception e) {
            // Then it's not one of those.
        }
        return tidy(value);
    }

    private static String tidy(double value) {
        return value == Math.rint(value) && Math.abs(value) < 1e6 ? String.valueOf((long) value) : String.format(Locale.US, "%.6g", value);
    }

    // ------------------------------------------------------------------ what the code says

    /**
     * Writes down what the code says for every number. It has to happen before the live page or a test program
     * changes one, or we'd think the change was typed in the code. Only does something the first time.
     */
    public static synchronized void rememberCode() {
        if (!code.isEmpty()) return;
        for (Class<?> group : Settings.class.getClasses()) rememberGroup(group, group.getSimpleName());
        rememberGroup(AimSettings.class, "Aim");
    }

    private static void rememberGroup(Class<?> group, String groupName) {
        for (Field field : group.getFields()) {
            String name = groupName + "." + field.getName();
            try {
                Object value = field.get(null);
                if (value instanceof double[]) {
                    rememberList((double[]) value, name);
                } else if (value instanceof double[][]) {
                    double[][] table = (double[][]) value;
                    for (int i = 0; i < table.length; i++) rememberList(table[i], name + "[" + i + "]");
                } else if (value instanceof Boolean || value instanceof java.lang.Number) {
                    code.put(name, read(name));
                }
            } catch (Exception e) {
                problem = "Couldn't read " + name;
            }
        }
    }

    private static void rememberList(double[] list, String name) {
        for (int i = 0; i < list.length; i++) code.put(name + "[" + i + "]", list[i]);
    }

    private static double codeSays(String name) throws Exception {
        rememberCode();
        Double value = code.get(name);
        return value != null ? value : read(name);
    }

    // ------------------------------------------------------------------ finding a number in Settings by its name

    private static double read(String name) throws Exception {
        Field field = find(name);
        if (field.getType() == boolean.class) return field.getBoolean(null) ? 1 : 0;
        if (field.getType().isArray()) return Array.getDouble(list(field, name), lastPlace(name));
        return field.getDouble(null);
    }

    private static void write(String name, double value) throws Exception {
        Field field = find(name);
        if (field.getType() == boolean.class) field.setBoolean(null, value != 0);
        else if (field.getType().isArray()) Array.setDouble(list(field, name), lastPlace(name), value);
        else if (field.getType() == int.class) field.setInt(null, (int) Math.round(value));
        else field.setDouble(null, value);
    }

    /** "Shooter.KS" means the field KS in the class Settings.Shooter. */
    private static Field find(String name) throws Exception {
        int dot = name.indexOf('.');
        int bracket = name.indexOf('[');
        String groupName = name.substring(0, dot);
        Class<?> group = groupName.equals("Aim") ? AimSettings.class : Class.forName(Settings.class.getName() + "$" + groupName);
        return group.getField(bracket < 0 ? name.substring(dot + 1) : name.substring(dot + 1, bracket));
    }

    /** The list a number is in. For "Shooter.DISTANCE_TABLE[3][1]" that's line 3 of the table. */
    private static Object list(Field field, String name) throws Exception {
        Object whole = field.get(null);
        if (field.getType() == double[].class) return whole;
        return Array.get(whole, Integer.parseInt(name.substring(name.indexOf('[') + 1, name.indexOf(']'))));
    }

    /** "Spots.STRAIGHT[0]" means number 0 in the list. */
    private static int lastPlace(String name) {
        return Integer.parseInt(name.substring(name.lastIndexOf('[') + 1, name.lastIndexOf(']')));
    }
}
