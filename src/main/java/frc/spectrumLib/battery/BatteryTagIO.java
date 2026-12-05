package frc.spectrumLib.battery;

/** Source of the battery tag reading: the USB reader, a sim stand-in, or nothing (replay). */
public interface BatteryTagIO {
    /**
     * Main thread, each loop: copy the latest reading into the inputs. Never blocks.
     *
     * @param mayRead true while disabled, so a match spends no USB traffic on the reader
     */
    void updateInputs(BatteryTagInputs inputs, boolean mayRead);

    BatteryTagIO NONE = (inputs, mayRead) -> {};

    static BatteryTagIO fixed(String uid, String tagName) {
        return (inputs, mayRead) -> {
            inputs.readerConnected = true;
            inputs.tagPresent = true;
            inputs.uid = uid;
            inputs.tagName = tagName;
            inputs.error = "";
            inputs.reads = Math.max(inputs.reads, 1);
        };
    }
}
