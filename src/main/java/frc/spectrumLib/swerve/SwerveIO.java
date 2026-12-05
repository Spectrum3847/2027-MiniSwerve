package frc.spectrumLib.swerve;

/** The drivetrain hardware. Replay uses {@link #NONE} and gets everything from the log. */
public interface SwerveIO {
    /** Swerve thread: wait for the next device signals and fill {@code out}. Must not log. */
    void waitForSample(SwerveSample out);

    /**
     * Swerve thread: command every module, right after {@link #waitForSample}.
     *
     * @param angle module directions (rad)
     * @param velocity wheel speeds (m/s)
     * @param steerVelocity planned module turn rate (rad/s), steer velocity feedforward
     * @param wheelForce force each wheel pushes along its direction (N), for feedforward
     */
    void setModules(
            double[] angle,
            double[] velocity,
            double[] steerVelocity,
            double[] wheelForce,
            ModuleCommands commands);

    /** Main thread: queue another config apply for devices that have not taken theirs. */
    default void retryFailedConfigs() {}

    void setNeutral();

    /** Main thread: brake or coast at neutral. A blocking config call; call only on a change. */
    default void setBrake(boolean brake) {}

    /** The swerve thread is starting (again). */
    default void open() {}

    /** The swerve thread is exiting (a sim clock must stop waiting for it). */
    default void close() {}

    /** Main thread, slow rate: currents, temperatures, connection. */
    void updateHealth(SwerveHealth out);

    /** Whether there is hardware (real or simulated) behind this IO. */
    default boolean hasHardware() {
        return true;
    }

    SwerveIO NONE =
            new SwerveIO() {
                @Override
                public void waitForSample(SwerveSample out) {}

                @Override
                public void setModules(
                        double[] angle,
                        double[] velocity,
                        double[] steerVelocity,
                        double[] wheelForce,
                        ModuleCommands commands) {}

                @Override
                public void setNeutral() {}

                @Override
                public void updateHealth(SwerveHealth out) {}

                @Override
                public boolean hasHardware() {
                    return false;
                }
            };
}
