package frc.spectrumLib.vision;

/** Where camera frames come from: the coprocessor over NetworkTables, or nothing (replay). */
public interface VisionIO {
    void updateInputs(VisionInputs inputs);

    VisionIO NONE = inputs -> {};
}
