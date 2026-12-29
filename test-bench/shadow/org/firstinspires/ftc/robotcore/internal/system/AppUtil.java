package org.firstinspires.ftc.robotcore.internal.system;

import java.io.File;

/** Only the one thing we use: where the robot saves files. The real one needs Android. */
public class AppUtil {
    public static final File FIRST_FOLDER = new File(System.getProperty("java.io.tmpdir"), "FIRST");
}
