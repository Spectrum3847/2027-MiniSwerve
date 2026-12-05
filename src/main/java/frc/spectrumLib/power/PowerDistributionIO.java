package frc.spectrumLib.power;

/** Where power distribution readings come from: the board through WPILib, or nothing. */
public interface PowerDistributionIO {
    /** Main thread, each loop. Never blocks. */
    void updateInputs(PowerDistributionInputs inputs);

    PowerDistributionIO NONE = inputs -> {};
}
