package frc.spectrumLib.battery;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

/** Logged inputs from the battery's NFC tag reader. */
public final class BatteryTagInputs implements LoggableInputs {
    public boolean readerConnected;

    public boolean tagPresent;

    /** Upper-case hex, no separators; "" with no tag. */
    public String uid = "";

    public String tagName = "";

    public long reads;

    public String error = "";

    /** Seconds, -1 if none yet. Polls only while disabled: in a match this is the pre-match age. */
    public double secondsSinceRead = -1;

    /** Input, not looked up in replay, so replay uses the list as it was. */
    public String listName = "";

    public String readerFirmware = "";

    @Override
    public void toLog(LogTable table) {
        table.put("ReaderConnected", readerConnected);
        table.put("TagPresent", tagPresent);
        table.put("TagUID", uid);
        table.put("TagName", tagName);
        table.put("Reads", reads);
        table.put("Error", error);
        // (s)
        table.put("SecondsSinceRead", secondsSinceRead);
        table.put("ListName", listName);
        table.put("ReaderFirmware", readerFirmware);
    }

    @Override
    public void fromLog(LogTable table) {
        readerConnected = table.get("ReaderConnected", false);
        tagPresent = table.get("TagPresent", false);
        uid = table.get("TagUID", "");
        tagName = table.get("TagName", "");
        reads = table.get("Reads", 0L);
        error = table.get("Error", "");
        secondsSinceRead = table.get("SecondsSinceRead", -1.0);
        listName = table.get("ListName", "");
        readerFirmware = table.get("ReaderFirmware", "");
    }
}
