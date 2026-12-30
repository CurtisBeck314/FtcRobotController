package org.firstinspires.ftc.teamcode.robot;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileOutputStream;
import java.io.FileReader;
import java.io.IOException;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Saves a few numbers in a small file on the robot, so they're still there after somebody turns it off or puts new code on it.
 * They're in the same folder as the measured numbers. If anything goes wrong, it acts like there's no file.
 */
public final class SmallFile {
    /** Goes up with every save and delete. A save that isn't the newest one for its file any more doesn't write. */
    private static final AtomicInteger count = new AtomicInteger();
    private static final Map<String, Integer> newest = new ConcurrentHashMap<>();

    private SmallFile() {
    }

    /** Writes them in the background, because the robot can't wait for that in the middle of a match. */
    public static void save(final String name, final double... numbers) {
        final int mine = count.incrementAndGet();
        newest.put(name, mine);
        Thread writer = new Thread(new Runnable() {
            @Override
            public void run() {
                write(name, numbers, mine);
            }
        }, "SmallFile");
        writer.setDaemon(true);
        writer.start();
    }

    private static synchronized void write(String name, double[] numbers, int mine) {
        if (newest.get(name) != mine) return;
        StringBuilder text = new StringBuilder();
        for (double number : numbers) text.append(number).append('\n');
        text.append("end\n");
        File file = find(name);
        file.getParentFile().mkdirs();
        try (FileOutputStream out = new FileOutputStream(file)) {
            out.write(text.toString().getBytes("UTF-8"));
            out.getFD().sync();
        } catch (IOException e) {
            file.delete();      // half a file is worse than none
        }
    }

    /** The numbers from save(), or null if there aren't exactly this many. */
    public static synchronized double[] load(String name, int howMany) {
        try (BufferedReader reader = new BufferedReader(new FileReader(find(name)))) {
            double[] numbers = new double[howMany];
            for (int i = 0; i < howMany; i++) numbers[i] = Double.parseDouble(reader.readLine());
            return "end".equals(reader.readLine()) ? numbers : null;
        } catch (Exception e) {
            return null;
        }
    }

    public static synchronized void delete(String name) {
        newest.put(name, count.incrementAndGet());
        find(name).delete();
    }

    private static File find(String name) {
        return new File(Measured.file.getParentFile(), name);
    }
}
