package com.qualcomm.robotcore.util;
/** Stands in for the class that asks Android what phone this is. */
public final class Device {
    public static boolean isRevControlHub() { return false; }
    public static boolean isRevDriverHub() { return false; }
    public static String getSerialNumberOrUnknown() { return "pretend"; }
    public static String getSerialNumber() { return "pretend"; }
}
