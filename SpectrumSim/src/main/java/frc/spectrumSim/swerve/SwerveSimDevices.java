package frc.spectrumSim.swerve;

/**
 * What {@link SwervePhysicsSim} moves: the simulated motors, encoders and gyro, from Phoenix's
 * simulator ({@link PhoenixSimDevices}) or our TalonFX models ({@link SwerveIOSim}). All values are
 * in the mechanism's direction (after inverts).
 */
interface SwerveSimDevices {
    /**
     * Drive motor stator current asked for now (A), before limits.
     *
     * @param driveMotorOmega drive rotor speed (rad/s), including the steer coupling
     */
    double driveAmps(int i, double driveMotorOmega, double batteryVolts, double dt);

    /** Steer motor stator current asked for now (A), before limits. */
    double steerAmps(int i, double steerMotorOmega, double batteryVolts, double dt);

    /**
     * @param steerRot module angle (rotations)
     * @param steerOmega module turn rate (rad/s)
     * @param driveRotorRot drive rotor position (rotations), including the steer coupling
     * @param driveMotorOmega drive rotor speed (rad/s)
     * @param encoderAlive the CANcoder has power (an unplugged one stops updating)
     */
    void sense(
            int i,
            double steerRot,
            double steerOmega,
            double driveRotorRot,
            double driveMotorOmega,
            double batteryVolts,
            boolean encoderAlive);

    /** Heading (rad), turn rate (rad/s), roll and pitch (rad) to the gyro. */
    void senseGyro(double heading, double omega, double roll, double pitch, double batteryVolts);
}
