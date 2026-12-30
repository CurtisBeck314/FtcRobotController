package tests;
import java.util.*;

/** Prints PASS if TeleOp's turret is never sure of the wrong half turn, and doesn't switch itself off for no reason. Whole matches on pretend turrets, with trouble. */
public final class Unsure {
    static int passed, failed;
    static void check(String what, boolean ok, String more) { if (ok) passed++; else failed++; System.out.println((ok ? "PASS  " : "FAIL  ") + what + "   (" + more + ")"); }
    static int count(String part) { int n = 0; for (String k : Whole.count.keySet()) if (k.contains(part)) n += Whole.count.get(k); return n; }

    static void matches(String what, int mayStartOff, String... properties) throws Exception {
        for (String q : properties) System.setProperty(q, q.equals("tele") ? "8" : "1");
        Whole.count.clear(); Whole.eg.clear(); Whole.main(new String[]{"1", "7"});
        for (String q : properties) System.clearProperty(q);
        int off = count("STARTS OFF"), sure = count("starts sure");
        check(what + ": the turret starts, and is never sure of the wrong side", sure > 30 && off <= mayStartOff && count("SURE BUT WRONG") == 0 && count("PAST THE CABLE") == 0, sure + " start sure, " + off + " off. " + Whole.eg);
    }

    public static void main(String[] a) throws Exception {
        String only = a.length > 0 ? a[0] : "";
        if (only.isEmpty() || only.equals("fast")) matches("The last program ended while it turned fast", 1, "noauto", "tele", "restart", "stopFast", "coast");
        if (only.isEmpty() || only.equals("hits")) matches("Other robots hit ours", 0, "noauto", "tele", "restart", "hits");
        if (only.isEmpty() || only.equals("A")) matches("Somebody leans on A in INIT", 12, "noauto", "tele", "restart", "holdA");
        if (only.isEmpty() || only.equals("quiet")) { Quiet2.main(new String[]{"3"}); check("A hub is quiet for up to 1.5 seconds while the turret turns: never sure of the wrong side after that", Quiet2.sureButWrong == 0, Quiet2.sureButWrong + " of 288"); }
        if (only.isEmpty() || only.equals("jump")) { R3.main(new String[]{"fault", "1", "21", "slip", "10", "2"}); check("The position wire jumps to another angle and stays there: the turret goes off before the cable", R3.pastCable <= R3.faults / 20, R3.pastCable + " of " + R3.faults + " past the cable"); }
        System.out.println(passed + " passed, " + failed + " failed");
    }
}
