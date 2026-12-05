package frc.spectrumSim.swerve;

import frc.spectrumLib.hardware.SimFaults;
import frc.spectrumLib.swerve.PhoenixSwerveConfig;
import frc.spectrumLib.swerve.SwerveIOPhoenix;

/**
 * The drivetrain on Phoenix's own simulator: the real {@link SwerveIOPhoenix}, with {@link
 * SwervePhysicsSim} moving its devices on a 1 kHz wall-clock thread. Not repeatable. Kept to check
 * our TalonFX models against CTRE's ({@code ./gradlew talonCrosscheck}).
 */
public final class PhoenixSwerveSim {
    private PhoenixSwerveSim() {}

    private static final double PHYSICS_HZ = 1000;

    public static SwerveIOPhoenix create(
            PhoenixSwerveConfig cfg, SwervePhysicsSim physics, SimFaults faults) {
        var io = new SwerveIOPhoenix(cfg, faults);
        var d = io.simDevices();
        physics.attach(
                cfg,
                new PhoenixSimDevices(
                        cfg, physics.steerMotor(), d.drive(), d.steer(), d.encoder(), d.pigeon()));
        physics.setSimFaults(faults);
        // Own 1 kHz thread so the simulated motors' 1 kHz loops see fresh positions.
        physics.start(PHYSICS_HZ);
        io.setSimPacer(start -> physics.waitForNextPeriod(start, cfg.signalHz()));
        return io;
    }
}
