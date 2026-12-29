package com.qualcomm.hardware.lynx;
import bench.FakeHub;
import com.qualcomm.robotcore.hardware.HardwareDevice;
/** Stands in for the real hub class in tests. The robot code is compiled against the real one. */
public class LynxModule implements HardwareDevice {
    public enum BulkCachingMode { OFF, MANUAL, AUTO }
    private final FakeHub hub;
    public LynxModule(FakeHub hub) { this.hub = hub; }
    public void setBulkCachingMode(BulkCachingMode m) { hub.caching = m.name(); }
    public void clearBulkCache() { hub.clear(); }
    /** Reads every encoder in one message. "fake" is what the SDK hands back when the hub didn't answer. */
    public BulkData getBulkData() { return new BulkData(!hub.bulk(), hub.analog.clone()); }
    public boolean isParent() { return hub.isControlHub; }
    public static class BulkData { private final boolean fake; private final double[] analog; BulkData(boolean fake, double[] analog) { this.fake = fake; this.analog = analog; } public boolean isFake() { return fake; } public double getAnalogInputVoltage(int port) { return fake ? 0 : analog[port]; } }
    @Override public Manufacturer getManufacturer() { return Manufacturer.Lynx; }
    @Override public String getDeviceName() { return "Pretend hub"; }
    @Override public String getConnectionInfo() { return "pretend"; }
    @Override public int getVersion() { return 1; }
    @Override public void resetDeviceConfigurationForOpMode() { }
    @Override public void close() { }
}
