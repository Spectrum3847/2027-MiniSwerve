package frc.spectrumLib.swerve;

/**
 * Marks readings stale for one sample when they jump farther than the robot can move. A rebooted
 * TalonFX forgets its config and reports rotor rotations (steer and, through coupling, distance
 * jump by the gear ratio), and a Pigeon 2 restarts yaw from zero; the main loop would only notice
 * at its next health check.
 *
 * <p>A stale module is re-primed by odometry on its next fresh sample; a stale gyro leaves heading
 * to the wheels for that sample.
 *
 * <p>Resets must never change the raw device readings this checks: code that calls {@code setYaw}
 * or {@code setPosition} would be rejected for a sample and must go through odometry's reset.
 *
 * <p>Swerve thread, on each raw sample before it is used or queued, so the logged sample (and
 * replay) already has the result. Allocation-free.
 */
public final class SampleGuard {
    private final double maxWheelSpeed;
    private final double maxSteerRate;
    private final double maxYawRate;
    private final double[] lastDistance;
    private final double[] lastAngle;
    private double lastYaw;
    private double lastTimestamp = Double.NaN;
    private long lastReadNanos;
    private final double minPeriod;
    private boolean yawJumped;
    private volatile long rejected;

    // Room over the physical limit (m, rad) for jitter and latency compensation.
    private static final double DISTANCE_SLACK = 0.01;

    private static final double ANGLE_SLACK = 0.1;
    private static final double YAW_SLACK = 0.1;

    /**
     * @param modules module count
     * @param maxWheelSpeed fastest a wheel can really move (m/s), with margin
     * @param maxSteerRate fastest a module can really turn (rad/s), with margin
     * @param maxYawRate fastest the robot can really spin (rad/s), with margin
     * @param minPeriod the thread's period (s): the least time a sample can span
     */
    public SampleGuard(
            int modules,
            double maxWheelSpeed,
            double maxSteerRate,
            double maxYawRate,
            double minPeriod) {
        this.minPeriod = minPeriod;
        this.maxWheelSpeed = maxWheelSpeed;
        this.maxSteerRate = maxSteerRate;
        this.maxYawRate = maxYawRate;
        lastDistance = new double[modules];
        lastAngle = new double[modules];
    }

    /** Clears moduleOk or gyroOk where a reading jumped since the last sample. */
    @SuppressWarnings("NonAtomicVolatileUpdate") // one writer: the swerve thread
    public void check(SwerveSample s) {
        boolean first = Double.isNaN(lastTimestamp);
        // Readings are latency-compensated, so a late read moves them further than the capture gap
        // says: allow the larger of capture and read gaps, at least one period.
        long now = System.nanoTime();
        double dt =
                first
                        ? 0
                        : Math.max(
                                minPeriod,
                                Math.max(
                                        s.timestamp - lastTimestamp, (now - lastReadNanos) * 1e-9));
        lastReadNanos = now;
        yawJumped = false;
        for (int i = 0; i < lastDistance.length; i++) {
            if (!first
                    && s.moduleOk[i]
                    && (Math.abs(s.distance[i] - lastDistance[i])
                                    > maxWheelSpeed * dt + DISTANCE_SLACK
                            || Math.abs(SwerveMath.angleModulus(s.angle[i] - lastAngle[i]))
                                    > maxSteerRate * dt + ANGLE_SLACK)) {
                s.moduleOk[i] = false;
                rejected = rejected + 1;
            }
            // After a reset the new readings agree with each other, so only the jump is rejected.
            lastDistance[i] = s.distance[i];
            lastAngle[i] = s.angle[i];
        }
        if (!first
                && s.gyroOk
                && Math.abs(SwerveMath.angleModulus(s.yaw - lastYaw))
                        > maxYawRate * dt + YAW_SLACK) {
            s.gyroOk = false;
            yawJumped = true;
            rejected = rejected + 1;
        }
        lastYaw = s.yaw;
        lastTimestamp = s.timestamp;
    }

    /** Yaw jumped on the last checked sample (a Pigeon reboot). */
    public boolean yawJumped() {
        return yawJumped;
    }

    public long rejected() {
        return rejected;
    }
}
