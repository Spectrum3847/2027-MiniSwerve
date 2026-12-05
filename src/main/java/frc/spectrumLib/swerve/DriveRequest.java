package frc.spectrumLib.swerve;

/**
 * What the main loop wants the drivetrain to do, read by the swerve thread every cycle. Immutable:
 * the main loop publishes a new one and the thread uses the latest.
 *
 * @param vx forward (m/s), field or robot frame per {@code fieldRelative}
 * @param vy left (m/s)
 * @param omega CCW rotation (rad/s)
 * @param fieldRelative vx/vy are field-frame; the thread rotates them by the live gyro heading
 * @param headingOffset with {@code useGyro}: field heading minus gyro yaw (rad), so the thread can
 *     use fresh yaw; without: the field heading itself (rad)
 * @param useGyro the gyro is good; false makes the thread use {@code headingOffset} as the heading
 * @param wheelForceFeedforwardX per-module force (N) along x, in the frame of vx/vy, or null (from
 *     a path follower such as Choreo)
 * @param wheelForceFeedforwardY per-module force (N) along y, or null
 * @param maxWheelVelocity top wheel speed this cycle (m/s), NaN for the configured one
 * @param maxDriveAcceleration wheel acceleration limit (m/s^2), NaN for configured
 * @param maxAngularVelocity turn-rate limit (rad/s), NaN for none
 * @param maxAngularAcceleration turn-acceleration limit (rad/s^2), NaN for none
 */
public record DriveRequest(
        Mode mode,
        double vx,
        double vy,
        double omega,
        boolean fieldRelative,
        double headingOffset,
        boolean useGyro,
        double[] wheelForceFeedforwardX,
        double[] wheelForceFeedforwardY,
        double maxWheelVelocity,
        double maxDriveAcceleration,
        double maxAngularVelocity,
        double maxAngularAcceleration) {

    public enum Mode {
        NEUTRAL,
        VELOCITY,
        /** Wheels in an X, so the robot is hard to push. */
        X_LOCK
    }

    public static final DriveRequest NEUTRAL =
            new DriveRequest(
                    Mode.NEUTRAL,
                    0,
                    0,
                    0,
                    false,
                    0,
                    true,
                    null,
                    null,
                    Double.NaN,
                    Double.NaN,
                    Double.NaN,
                    Double.NaN);

    public static DriveRequest velocity(
            double vx,
            double vy,
            double omega,
            boolean fieldRelative,
            double headingOffset,
            boolean useGyro) {
        return new DriveRequest(
                Mode.VELOCITY,
                vx,
                vy,
                omega,
                fieldRelative,
                headingOffset,
                useGyro,
                null,
                null,
                Double.NaN,
                Double.NaN,
                Double.NaN,
                Double.NaN);
    }

    /** This cycle's limits (m/s, m/s^2, rad/s, rad/s^2); NaN keeps the default. */
    public DriveRequest withLimits(
            double maxWheelVelocity,
            double maxDriveAcceleration,
            double maxAngularVelocity,
            double maxAngularAcceleration) {
        return new DriveRequest(
                mode,
                vx,
                vy,
                omega,
                fieldRelative,
                headingOffset,
                useGyro,
                wheelForceFeedforwardX,
                wheelForceFeedforwardY,
                maxWheelVelocity,
                maxDriveAcceleration,
                maxAngularVelocity,
                maxAngularAcceleration);
    }

    public static final DriveRequest X_LOCK =
            new DriveRequest(
                    Mode.X_LOCK,
                    0,
                    0,
                    0,
                    false,
                    0,
                    true,
                    null,
                    null,
                    Double.NaN,
                    Double.NaN,
                    Double.NaN,
                    Double.NaN);
}
