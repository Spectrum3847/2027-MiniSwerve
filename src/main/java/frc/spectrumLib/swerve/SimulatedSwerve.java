package frc.spectrumLib.swerve;

/** A drivetrain in the desktop sim (SpectrumSim): its IO and the true pose behind it. */
public interface SimulatedSwerve {
    SwerveIO io();

    /** Main thread: logs the true pose and odometry's error. Robot logic never reads it. */
    void logTruth(double odometryX, double odometryY);
}
