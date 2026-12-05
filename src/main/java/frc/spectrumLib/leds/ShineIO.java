package frc.spectrumLib.leds;

/**
 * One SpectrumShine LED controller: the board on CAN, a sim stand-in, or nothing (replay).
 *
 * <p>The board draws up to eight slots, each an animation over a range of LEDs. The IO sends only
 * what changed, and repeats it now and then so a board that lost power comes back right.
 */
public interface ShineIO {
    /** Main thread, each loop. Never blocks. */
    void updateInputs(ShineInputs inputs);

    /**
     * Cheap to call every loop with the same values.
     *
     * @param slot 0..7; higher slots draw over lower
     * @param pattern {@link LedPattern#OFF} lets lower slots show through
     * @param start first LED (output A's LEDs come first, then output B's)
     * @param brightness 0..255
     */
    default void setSlot(int slot, LedPattern pattern, int start, int length, int brightness) {}

    /** Main thread, each loop, after the slots are set. Never blocks. */
    default void send() {}

    ShineIO NONE = inputs -> {};

    static ShineIO simulated() {
        return inputs -> {
            inputs.connected = true;
            inputs.timeSynced = true;
            inputs.anySlot = true;
            inputs.outputScale = 1.0;
            inputs.batteryVolts = 12.5;
            inputs.railVolts = 5.0;
            inputs.firmware = "sim";
        };
    }
}
