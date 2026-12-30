package com.qualcomm.hardware.gobilda;
import bench.*;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import org.firstinspires.ftc.robotcore.external.navigation.*;
/**
 * Stands in for the real Pinpoint class in tests. It behaves like the real one where it matters:
 * readings only change on update(), a reset takes a quarter second, setPosition shows up on the
 * next update, and unplugged pods report a fault.
 */
public class GoBildaPinpointDriver implements HardwareDevice {
    public enum DeviceStatus { NOT_READY, READY, CALIBRATING, FAULT_X_POD_NOT_DETECTED, FAULT_Y_POD_NOT_DETECTED, FAULT_NO_PODS_DETECTED, FAULT_IMU_RUNAWAY, FAULT_BAD_READ }
    public enum EncoderDirection { FORWARD, REVERSED }
    public enum GoBildaOdometryPods { goBILDA_SWINGARM_POD, goBILDA_4_BAR_POD }

    private final FakeHub hub; private final Chassis c;
    // what the device believes, integrated from the chassis' true motion
    private double x, y, h, lastX, lastY, lastH;
    private double readyAt = 0; private double sx, sy, sh, svx, svy, svh; private DeviceStatus status = DeviceStatus.NOT_READY;
    public double scaleError = 0.002, headingDriftPerTurn = Math.toRadians(0.3);
    /** How the pretend robot is really built: forward pod this far left, sideways pod this far forward (inches), and which way each one counts. */
    public double podLeft = 0, podForward = 0; public boolean forwardBackward = false, sidewaysBackward = false, podsSwapped = false; /** off the floor, or its wheel is jammed */ public boolean forwardStuck = false, sidewaysStuck = false; public double forwardSlip = 1;
    private double saidLeft = 0, saidForward = 0, saidScale = 1; private boolean saidForwardReversed = false, saidSidewaysReversed = false;
    public DeviceStatus fault = null; public boolean frozen = false; public int resets = 0;

    public GoBildaPinpointDriver(FakeHub hub, Chassis c) { this.hub = hub; this.c = c; lastX = c.x; lastY = c.y; lastH = c.h; c.watchers.add(this::track); }

    private void track() {
        double dx = c.x - lastX, dy = c.y - lastY, dh = c.h - lastH; lastX = c.x; lastY = c.y; lastH = c.h;
        if (hub.world.t < readyAt || frozen) return;
        // turn the true movement into robot directions, then into what the device thinks is the field
        double fwd = dx * Math.cos(c.h) + dy * Math.sin(c.h), left = -dx * Math.sin(c.h) + dy * Math.cos(c.h);
        fwd *= 1 + scaleError; left *= 1 - scaleError;
        double seen = dh * (1 + headingDriftPerTurn / (2 * Math.PI)) * saidScale;
        double podF = fwd - podLeft * dh, podS = left + podForward * dh;                 // what each pod rolls
        podF *= forwardSlip; if (forwardStuck) podF = 0; if (sidewaysStuck) podS = 0;
        if (podsSwapped) { double t = podF; podF = podS; podS = t; }
        if (forwardBackward != saidForwardReversed) podF = -podF; if (sidewaysBackward != saidSidewaysReversed) podS = -podS;
        fwd = podF + saidLeft * seen; left = podS - saidForward * seen;                  // what the device works out from that
        h += seen;
        x += fwd * Math.cos(h) - left * Math.sin(h); y += fwd * Math.sin(h) + left * Math.cos(h);
    }
    public double nanUntil = -1, badUntil = -1;
    /** Its power blinks: it starts over at 0, 0, 0 with factory settings, and calibrates for a moment. */
    public void blink(double seconds) { x = y = h = 0; saidLeft = saidForward = 0; saidScale = 1; saidForwardReversed = saidSidewaysReversed = false; readyAt = hub.world.t + seconds; }
    public void powerBlink(double seconds) { blink(seconds); } public void blink() { blink(0.4); }
    public void setTo(double a, double b, double c) { x = a; y = b; h = c; }
    /** As if the program before this one had set it up and left it counting: it knows right where the robot is. */
    public void knowsWhereWeAre() { x = lastX = c.x; y = lastY = c.y; h = lastH = c.h; }
    public void jump(double dx, double dy, double dh) { x += dx; y += dy; h += dh; }
    /** The real one works its speeds out from the pods too, so a dead pod shows no speed. */
    private void speeds() {
        double seen = c.w * (1 + headingDriftPerTurn / (2 * Math.PI)) * saidScale, podF = c.vf * (1 + scaleError) - podLeft * c.w, podS = c.vl * (1 - scaleError) + podForward * c.w;
        podF *= forwardSlip; if (forwardStuck) podF = 0; if (sidewaysStuck) podS = 0;
        if (podsSwapped) { double t = podF; podF = podS; podS = t; }
        if (forwardBackward != saidForwardReversed) podF = -podF; if (sidewaysBackward != saidSidewaysReversed) podS = -podS;
        double fwd = podF + saidLeft * seen, left = podS - saidForward * seen; if (frozen) fwd = left = seen = 0;
        svx = fwd * Math.cos(h) - left * Math.sin(h); svy = fwd * Math.sin(h) + left * Math.cos(h); svh = seen;
    }
    public void update() {
        if (!hub.i2c() || hub.world.t < badUntil) { status = DeviceStatus.FAULT_BAD_READ; return; }
        status = fault != null ? fault : hub.world.t < readyAt ? DeviceStatus.CALIBRATING : DeviceStatus.READY;
        sx = x; sy = y; sh = h; speeds();
        if (hub.world.t < nanUntil) { sx = sy = sh = svx = svy = svh = Double.NaN; }
    }
    public void setOffsets(double a, double b, DistanceUnit u) { hub.i2c(); saidLeft = u.toInches(a); saidForward = u.toInches(b); }
    public void setEncoderResolution(GoBildaOdometryPods p) { hub.i2c(); }
    public void setEncoderResolution(double t, DistanceUnit u) { hub.i2c(); }
    public void setEncoderDirections(EncoderDirection a, EncoderDirection b) { hub.i2c(); saidForwardReversed = a == EncoderDirection.REVERSED; saidSidewaysReversed = b == EncoderDirection.REVERSED; }
    public void setYawScalar(double s) { hub.i2c(); saidScale = s; }
    public void resetPosAndIMU() { hub.i2c(); x = y = h = 0; readyAt = hub.world.t + 0.25; resets++; if (c.speed() > 0.5) throw new IllegalStateException("Pinpoint reset while moving"); }
    public void recalibrateIMU() { hub.i2c(); readyAt = hub.world.t + 0.25; }
    public void setPosition(Pose2D p) { hub.i2c(); if (hub.world.t < readyAt) return; x = p.getX(DistanceUnit.INCH); y = p.getY(DistanceUnit.INCH); h = p.getHeading(AngleUnit.RADIANS); }
    public DeviceStatus getDeviceStatus() { return status; }
    public double getPosX(DistanceUnit u) { return u.fromInches(sx); }
    public double getPosY(DistanceUnit u) { return u.fromInches(sy); }
    public double getHeading(AngleUnit u) { return u.fromRadians(sh); }
    public double getHeading(UnnormalizedAngleUnit u) { return u.fromRadians(sh); }
    public double getVelX(DistanceUnit u) { return u.fromInches(svx); }
    public double getVelY(DistanceUnit u) { return u.fromInches(svy); }
    public double getHeadingVelocity(UnnormalizedAngleUnit u) { return u.fromRadians(svh); }
    public int getEncoderX() { return (int) (x * 500); } public int getEncoderY() { return (int) (y * 500); }
    public enum ErrorDetectionType { NONE, CRC, LOCAL_TEST } public void setErrorDetectionType(ErrorDetectionType e) { }
    public int getDeviceVersion() { return 3; } public double getFrequency() { return 1500; } public int getLoopTime() { return 650; }
    public float getYawScalar() { return (float) saidScale; }
    @Override public Manufacturer getManufacturer() { return Manufacturer.GoBilda; }
    @Override public String getDeviceName() { return "Pretend Pinpoint"; }
    @Override public String getConnectionInfo() { return "pretend"; }
    @Override public int getVersion() { return 1; }
    @Override public void resetDeviceConfigurationForOpMode() { }
    @Override public void close() { }
}
