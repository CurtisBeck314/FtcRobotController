package bench;

import java.io.File;
import java.io.IOException;

/** A new, empty folder for every test, like a robot that was never used. */
public final class TempFolder {
    public static File measured() {
        try { File f = File.createTempFile("robot", ""); f.delete(); f.mkdirs(); f.deleteOnExit(); return new File(f, "measured.txt"); } catch (IOException e) { throw new RuntimeException(e); }
    }
}
