package bench;

/** Numbers for a real motor, from the maker's published 12 V figures. */
public final class MotorSpec {
    public final double freeRpm, stallNm, stallAmps, freeAmps, ticksPerRev;
    public final double ohms, ke, kt;

    public MotorSpec(double freeRpm, double stallNm, double stallAmps, double freeAmps, double ticksPerRev) {
        this.freeRpm = freeRpm; this.stallNm = stallNm; this.stallAmps = stallAmps;
        this.freeAmps = freeAmps; this.ticksPerRev = ticksPerRev;
        ohms = 12.0 / stallAmps;
        ke = (12.0 - freeAmps * ohms) / (freeRpm * 2 * Math.PI / 60);
        kt = stallNm / stallAmps;
    }

    /** goBILDA 5203 Yellow Jacket at the output shaft of gearbox `ratio` (1 = bare 6000 RPM motor). */
    public static MotorSpec goBilda(double ratio) {
        return new MotorSpec(6000 / ratio, 0.1442 * ratio * (ratio > 1.5 ? 0.9 : 1), 9.2, 0.25, 28 * ratio);
    }
}
