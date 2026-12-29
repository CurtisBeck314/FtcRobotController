package org.firstinspires.ftc.teamcode.telemetry;

/** Small helpers that turn numbers and words into text for the log file and the web page. */
final class TextTools {
    private static final long[] TENS = {1, 10, 100, 1000, 10000, 100000, 1000000};

    /**
     * Adds a number to the text, such as 12.34. This does the same job as String.format but is
     * much faster, and we do it a few thousand times a second. Writes nothing for "not a number".
     */
    static void addNumber(StringBuilder text, double value, int digits) {
        if (Double.isNaN(value) || Double.isInfinite(value)) return;
        if (Math.abs(value) > 1e12) { // too big for the quick way below, and surely a mistake
            text.append(value);
            return;
        }
        long scaled = Math.round(value * TENS[digits]);
        if (scaled < 0) {
            text.append('-');
            scaled = -scaled;
        }
        text.append(scaled / TENS[digits]);
        long fraction = scaled % TENS[digits];
        if (fraction == 0) return;
        text.append('.');
        for (int d = digits - 1; d >= 0 && fraction > 0; d--) {
            text.append((char) ('0' + fraction / TENS[d]));
            fraction %= TENS[d];
        }
    }

    /** Adds words to a CSV line. Quotes them if they hold a comma, a quote or a new line. */
    static void addCsvWords(StringBuilder text, String words) {
        if (words == null) return;
        boolean plain = true;
        for (int i = 0; i < words.length(); i++) {
            char c = words.charAt(i);
            if (c == ',' || c == '"' || c == '\n' || c == '\r') plain = false;
        }
        if (plain) {
            text.append(words);
        } else {
            text.append('"');
            text.append(words.replace("\"", "\"\"").replace('\n', ' ').replace('\r', ' '));
            text.append('"');
        }
    }

    /** Adds words to a web (JSON) message, with quotes around them. */
    static void addJsonWords(StringBuilder text, String words) {
        if (words == null) {
            text.append("null");
            return;
        }
        text.append('"');
        for (int i = 0; i < words.length(); i++) {
            char c = words.charAt(i);
            if (c == '"' || c == '\\') {
                text.append('\\').append(c);
            } else if (c < 0x20) {
                text.append(' ');
            } else {
                text.append(c);
            }
        }
        text.append('"');
    }

    /** Adds a number to a web (JSON) message. "Not a number" becomes null. */
    static void addJsonNumber(StringBuilder text, double value, int digits) {
        if (Double.isNaN(value) || Double.isInfinite(value)) {
            text.append("null");
        } else {
            addNumber(text, value, digits);
        }
    }

    private TextTools() {}
}
