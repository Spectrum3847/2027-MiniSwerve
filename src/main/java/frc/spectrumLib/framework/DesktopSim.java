package frc.spectrumLib.framework;

import frc.spectrumLib.hardware.SimFaults;
import frc.spectrumLib.swerve.PhoenixSwerveConfig;
import frc.spectrumLib.swerve.SimulatedSwerve;
import frc.spectrumLib.swerve.SwerveSimSpec;
import java.util.ServiceLoader;

/**
 * The desktop simulation as robot code sees it. SpectrumSim implements it and is found with {@link
 * ServiceLoader}, so the robot jar carries none of it.
 *
 * <p>Order: {@link #load} first in robot init (it fixes sim time before logging reads it), build
 * subsystems with their sim parts, {@link #start} last in init, {@link #loopStarted} / {@link
 * #loopDone} around every main loop.
 */
public interface DesktopSim {
    /**
     * @param scripted a sim script runs, so default to as fast as possible instead of real time
     * @return the sim, or null when SpectrumSim is not on the classpath
     */
    static DesktopSim load(boolean scripted) {
        DesktopSim sim;
        try {
            sim = ServiceLoader.load(DesktopSim.class).findFirst().orElse(null);
        } catch (java.util.ServiceConfigurationError e) {
            throw new IllegalStateException(
                    "SpectrumSim is on the classpath but would not load", e);
        }
        if (sim != null) {
            sim.init(scripted);
        }
        return sim;
    }

    void init(boolean scripted);

    /** A simulated drivetrain: the IO the swerve thread uses plus the physics behind it. */
    SimulatedSwerve swerve(PhoenixSwerveConfig cfg, SwerveSimSpec spec, SimFaults faults);

    /**
     * Simulated cameras that send {@code VisionFrame}s on their NetworkTables topics from the true
     * pose. Call after {@link #swerve}.
     *
     * @param names camera names (their topics)
     * @return whether the cameras are simulated (not with Phoenix's wall-clock simulator)
     */
    boolean cameras(
            org.wpilib.fields.Field field,
            String[] names,
            org.wpilib.math.geometry.Transform3d[] robotToCamera);

    void start();

    /** Main thread, first thing each main loop. */
    void loopStarted();

    /** Main thread, last thing each main loop. */
    void loopDone();
}
