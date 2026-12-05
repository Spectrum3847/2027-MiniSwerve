package frc.spectrumLib.power;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

/** Logged inputs from the power distribution board (CTRE PDP or REV PDH) through WPILib. */
public final class PowerDistributionInputs implements LoggableInputs {
    /** Read this loop and the battery at least 4 V; otherwise the rest read 0 or low. */
    public boolean connected;

    public double voltage;

    public double totalCurrent;

    public double temperature;

    /** (A) Length is the channel count (16 PDP, 24 PDH). */
    public double[] channelCurrents = new double[0];

    /** "major.minor.fix" read at boot, or "" if unread. */
    public String firmware = "";

    public String error = "";

    @Override
    public void toLog(LogTable table) {
        table.put("Connected", connected);
        // (V)
        table.put("Voltage", voltage);
        // (A)
        table.put("TotalCurrent", totalCurrent);
        // (C)
        table.put("Temperature", temperature);
        // (A), channel 0 first
        table.put("ChannelCurrents", channelCurrents);
        table.put("Firmware", firmware);
        table.put("Error", error);
    }

    @Override
    public void fromLog(LogTable table) {
        connected = table.get("Connected", connected);
        voltage = table.get("Voltage", voltage);
        totalCurrent = table.get("TotalCurrent", totalCurrent);
        temperature = table.get("Temperature", temperature);
        channelCurrents = table.get("ChannelCurrents", channelCurrents);
        firmware = table.get("Firmware", firmware);
        error = table.get("Error", error);
    }
}
