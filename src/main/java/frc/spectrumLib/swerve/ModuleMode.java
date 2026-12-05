package frc.spectrumLib.swerve;

/** What one swerve module can still do; a fault only changes that module's mode. */
public enum ModuleMode {
    NORMAL,
    /** Drive motor out: drive coasts, wheel is steered along its rolling direction. */
    STEER_ONLY,
    /** Steer motor out, or angle never known since boot: drive and steer coast. */
    COAST
}
