package frc.spectrumLib.leds;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

/** Logged inputs from one SpectrumShine LED controller (its status and power frames). */
public final class ShineInputs implements LoggableInputs {
    /** A status frame arrived in the last half second. */
    public boolean connected;

    public int faults;

    public int stickyFaults;

    /**
     * What is holding the LED current down: 0 nothing, 1 the board's configured limit, 2 battery
     * voltage, 3 temperature, 4 heat budget, 5 rail sag, 6 off.
     */
    public int limitReason;

    public int temperatureC;

    /** Share of the asked brightness going out after the current limit, 0..1. */
    public double outputScale;

    public boolean timeSynced;

    public boolean anySlot;

    public double batteryVolts;

    public double railVolts;

    public double measuredAmps;

    public double estimatedAmps;

    public String firmware = "";

    public String uid = "";

    /** Times the board booted (power or reset) while we ran. */
    public long boots;

    public long framesSent;

    public long sendErrors;

    @Override
    public void toLog(LogTable table) {
        table.put("Connected", connected);
        table.put("Faults", faults);
        table.put("StickyFaults", stickyFaults);
        table.put("LimitReason", limitReason);
        // (C)
        table.put("TemperatureC", temperatureC);
        table.put("OutputScale", outputScale);
        table.put("TimeSynced", timeSynced);
        table.put("AnySlot", anySlot);
        // (V)
        table.put("BatteryVolts", batteryVolts);
        // (V)
        table.put("RailVolts", railVolts);
        // (A)
        table.put("MeasuredAmps", measuredAmps);
        // (A)
        table.put("EstimatedAmps", estimatedAmps);
        table.put("Firmware", firmware);
        table.put("UID", uid);
        table.put("Boots", boots);
        table.put("FramesSent", framesSent);
        table.put("SendErrors", sendErrors);
    }

    @Override
    public void fromLog(LogTable table) {
        connected = table.get("Connected", false);
        faults = table.get("Faults", 0);
        stickyFaults = table.get("StickyFaults", 0);
        limitReason = table.get("LimitReason", 0);
        temperatureC = table.get("TemperatureC", 0);
        outputScale = table.get("OutputScale", 0.0);
        timeSynced = table.get("TimeSynced", false);
        anySlot = table.get("AnySlot", false);
        batteryVolts = table.get("BatteryVolts", 0.0);
        railVolts = table.get("RailVolts", 0.0);
        measuredAmps = table.get("MeasuredAmps", 0.0);
        estimatedAmps = table.get("EstimatedAmps", 0.0);
        firmware = table.get("Firmware", "");
        uid = table.get("UID", "");
        boots = table.get("Boots", 0L);
        framesSent = table.get("FramesSent", 0L);
        sendErrors = table.get("SendErrors", 0L);
    }
}
