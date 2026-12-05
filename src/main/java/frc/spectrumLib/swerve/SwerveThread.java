package frc.spectrumLib.swerve;

/**
 * The 250 Hz drivetrain loop: read every device, turn the latest {@link DriveRequest} into module
 * commands from that fresh reading, send them, and queue the sample for the main loop.
 *
 * <p>Runs only when there is hardware; in replay it never starts. It never logs (AdvantageKit is
 * main-thread only) and allocates nothing per cycle. Faults are counted and the last message kept,
 * for the main loop to log.
 *
 * <p>Three guards keep one bad moment from costing the match: anything a cycle throws (errors
 * included) is caught and the loop goes on; a request not renewed for {@link
 * #STALE_REQUEST_SECONDS} becomes a controlled stop (a stalled main loop must not leave the robot
 * driving its last stick command); a non-finite request or plan is dropped and the planner
 * restarted from the measured wheels, since a NaN would otherwise stay in it. The main loop
 * restarts the thread if it ends ({@link #alive}, {@link #start}).
 *
 * <p>Over 400 lines: one cycle's path (read, guard, plan, send) stays in one file.
 *
 * <p>Index: {@link #start} | {@link #setRequest} | {@link #run} | {@link #computeTargets}
 */
public final class SwerveThread {
    private final SwerveIO io;
    private final SampleQueue queue;
    private final double[] mx;
    private final double[] my;
    private final double periodSeconds;
    private final int priority;

    private volatile DriveRequest request = DriveRequest.NEUTRAL;
    private final double maxWheelVelocity;
    private volatile boolean useSetpointGenerator;
    private volatile double rotationLookahead;
    private volatile double maxDriveAcceleration = 10.0;
    private volatile double maxSteerVelocity = 20.0;
    private volatile double busVoltage = 12.0;

    // Last field heading used (rad), held and advanced while the gyro's samples are stale.
    private double heldHeading = Double.NaN;

    private volatile double maxSteerAcceleration =
            SwerveSetpointGenerator.DEFAULT_STEER_ACCELERATION;
    private final SwerveSetpointGenerator generator;

    private volatile boolean useRobotAccelerationLimiter;

    private volatile double maxAngularAcceleration = 60.0;
    private final RobotAccelerationLimiter limiter;

    // Heading in a non-turning frame (rad) for the limiter: summed yaw rate (the commanded rate
    // while the gyro is stale). Only its changes matter.
    private double frameHeading;

    private final double[] steerVelocity;
    private final double[] current;
    private final boolean[] pushing;
    private boolean allPushing;
    private final double[] robotFx;
    private final double[] robotFy;

    // Null: none. Replaced by the main thread at boot.
    private volatile DriveAccelerationFeedforward accelerationFeedforward;

    private final double[] planForce;

    // Replaced (never mutated) by the main thread.
    private volatile ModuleCommands commands;

    // Turn rate sent last cycle (rad/s), for the turn-acceleration limit.
    private double lastOmega;

    private volatile boolean running;
    private volatile Thread thread;

    private volatile boolean dieForSim;

    private volatile boolean restarted;

    // Increments with every setRequest: how the thread knows the main loop is alive.
    private volatile long requestSeq;

    private long seenRequestSeq = -1;
    private int cyclesSinceRequest;
    private final int staleRequestCycles;
    private volatile long staleRequestCycleCount;
    private volatile long nonFinite;

    /**
     * How long the last request is obeyed without renewal (s). The main loop sends one every 10 ms;
     * 0.25 s covers a garbage collection, and a robot at full speed travels about a meter in it.
     */
    public static final double STALE_REQUEST_SECONDS = 0.25;

    // Ramp to a stop, robot frame, wheels held.
    private static final DriveRequest STOP = DriveRequest.velocity(0, 0, 0, false, 0, true);

    private final double[] zeros;
    private volatile long faults;
    private volatile String lastFault = "";
    private volatile long cycles;
    private volatile long staleCycles;
    private Class<?> lastFaultClass;
    private String lastFaultMessage;
    private int faultsInRow;

    // Failing cycles in a row the motors hold their last setpoint before going neutral.
    static final int MAX_FAULTS_HOLDING = 25;

    private final SwerveSample sample;
    private final double[] chassis = new double[3];
    private final double[] lastTargetAngle;
    private final double[] wheelForce;
    private boolean haveTargets;
    private double lastTimestamp;

    /**
     * @param mx module x positions (m), FL FR BL BR
     * @param my module y positions (m)
     * @param maxWheelVelocity top wheel speed (m/s)
     * @param periodSeconds nominal loop period (0.004 for 250 Hz)
     * @param priority real-time priority on the robot, 0 for none
     */
    public SwerveThread(
            SwerveIO io,
            SampleQueue queue,
            double[] mx,
            double[] my,
            double maxWheelVelocity,
            double periodSeconds,
            int priority) {
        this.io = io;
        this.queue = queue;
        this.mx = mx.clone();
        this.my = my.clone();
        this.maxWheelVelocity = maxWheelVelocity;
        this.periodSeconds = periodSeconds;
        this.priority = priority;
        int n = mx.length;
        sample = new SwerveSample(n);
        lastTargetAngle = new double[n];
        wheelForce = new double[n];
        steerVelocity = new double[n];
        current = new double[n];
        pushing = new boolean[n];
        robotFx = new double[n];
        robotFy = new double[n];
        planForce = new double[n];
        commands = ModuleCommands.allNormal(n);
        zeros = new double[n];
        staleRequestCycles = (int) Math.ceil(STALE_REQUEST_SECONDS / periodSeconds);
        generator = new SwerveSetpointGenerator(mx, my);
        limiter = new RobotAccelerationLimiter(mx, my);
        guard =
                new SampleGuard(
                        n,
                        2 * maxWheelVelocity,
                        MAX_REAL_STEER_RATE,
                        MAX_REAL_YAW_RATE,
                        periodSeconds);
    }

    // Guard limit: fastest a module really turns (rad/s, MK4i free speed ~29) with margin.
    private static final double MAX_REAL_STEER_RATE = 40;

    // Guard limit: fastest the robot really spins (rad/s) with margin.
    private static final double MAX_REAL_YAW_RATE = 25;

    private final SampleGuard guard;

    // After a yaw jump (Pigeon reboot), new requests to wait for before trusting yaw again: the
    // heading offset must first follow the new yaw. Two, since the first may predate the jump.
    private int yawHoldRequests;

    private DriveRequest lastSeenRequest;

    /** Robot init, and again from the main loop if the thread ends. No-op while running. */
    public void start() {
        Thread old = thread;
        if (old != null && old.isAlive()) {
            return;
        }
        restarted = old != null;
        running = true;
        Thread t = new Thread(this::run, "Swerve250Hz");
        t.setDaemon(true);
        thread = t;
        t.start();
    }

    public boolean alive() {
        Thread t = thread;
        return t != null && t.isAlive();
    }

    /** Sim only: ends the thread at its next cycle, as if it had died. */
    public void dieForSim() {
        dieForSim = true;
    }

    public void stop() {
        running = false;
    }

    /** Main thread, from the next cycle on. */
    public void setModuleCommands(ModuleCommands c) {
        commands = c;
    }

    /** Main thread, from the next cycle on. */
    @SuppressWarnings("NonAtomicVolatileUpdate") // one writer: the main thread
    public void setRequest(DriveRequest r) {
        request = r;
        requestSeq++;
    }

    public long staleRequestCycles() {
        return staleRequestCycleCount;
    }

    public long nonFinite() {
        return nonFinite;
    }

    /** Seconds ahead to rotate field-relative requests by the yaw rate, for lag. Boot only. */
    public void setRotationLookahead(double seconds) {
        rotationLookahead = seconds;
    }

    /**
     * Main thread, at boot.
     *
     * @param maxDriveAcceleration largest wheel speed change (m/s^2)
     * @param maxSteerVelocity fastest module turn (rad/s)
     * @param maxSteerAcceleration how fast a module's turn rate may change (rad/s^2)
     */
    public void setSetpointGenerator(
            boolean enabled,
            double maxDriveAcceleration,
            double maxSteerVelocity,
            double maxSteerAcceleration) {
        this.maxDriveAcceleration = maxDriveAcceleration;
        this.maxSteerVelocity = maxSteerVelocity;
        this.maxSteerAcceleration = maxSteerAcceleration;
        this.useSetpointGenerator = enabled;
    }

    /** Null: off. Main thread, at boot. */
    public void setMotorLimit(DriveMotorLimit limit) {
        generator.setMotorLimit(limit);
        limiter.setMotorLimit(limit);
    }

    /**
     * Plans with {@link RobotAccelerationLimiter} instead of the setpoint generator, using the
     * limits given to {@link #setSetpointGenerator}. Main thread, at boot.
     *
     * @param maxAngularAcceleration largest turn acceleration (rad/s^2)
     */
    public void setRobotAccelerationLimiter(boolean enabled, double maxAngularAcceleration) {
        this.maxAngularAcceleration = maxAngularAcceleration;
        useRobotAccelerationLimiter = enabled;
    }

    /**
     * Null: off. Used only with a planner, and only when the request carries no wheel forces (a
     * path follower's already include its acceleration). Main thread, at boot.
     */
    public void setAccelerationFeedforward(DriveAccelerationFeedforward feedforward) {
        accelerationFeedforward = feedforward;
    }

    /** Ignored outside 6 to 16 V, so a bad reading never plans zero or wild acceleration. */
    public void setBusVoltage(double volts) {
        if (volts >= 6.0 && volts <= 16.0) {
            busVoltage = volts;
        }
    }

    public long faults() {
        return faults;
    }

    public String lastFault() {
        return lastFault;
    }

    public long rejectedJumps() {
        return guard.rejected();
    }

    public long staleCycles() {
        return staleCycles;
    }

    public long cycles() {
        return cycles;
    }

    // Only this thread writes the counters, so the volatile increments are safe.
    @SuppressWarnings({"deprecation", "NonAtomicVolatileUpdate"})
    private void run() {
        if (priority > 0) {
            org.wpilib.system.Threads.setCurrentThreadPriority(priority);
        }
        try {
            io.open();
        } catch (Throwable e) {
            faults++;
            lastFault = e.toString();
        }
        while (running) {
            if (dieForSim) {
                dieForSim = false;
                io.close(); // the sim clock must not wait for a dead thread
                return;
            }
            try {
                io.waitForSample(sample);
                if (restarted) {
                    // New thread after the old one ended: plan from where the wheels are.
                    restarted = false;
                    haveTargets = false;
                    lastTimestamp = 0;
                    resetGenerator();
                }
                guard.check(sample);
                if (guard.yawJumped()) {
                    yawHoldRequests = 2;
                    lastSeenRequest = request;
                }
                staleCycles = sample.allGood ? 0 : staleCycles + 1;
                // Late signals never stop the drivetrain: a stale module is planned from its last
                // target.
                computeTargets(freshRequest());
                if (finite(sample.targetAngle)) {
                    System.arraycopy(
                            sample.targetAngle, 0, lastTargetAngle, 0, lastTargetAngle.length);
                }
                lastTimestamp = sample.timestamp;
                queue.offer(sample);
                cycles++;
                faultsInRow = 0;
            } catch (Throwable e) {
                // Errors too: this thread ending would leave the robot unable to drive.
                faults++;
                faultsInRow++;
                // Only when the fault changes: no string per cycle for a persistent bug.
                if (e.getClass() != lastFaultClass
                        || !java.util.Objects.equals(e.getMessage(), lastFaultMessage)) {
                    lastFaultClass = e.getClass();
                    lastFaultMessage = e.getMessage();
                    lastFault = e.toString();
                }
                // Our own bug, not a device fault: motors keep their last setpoint, so a one-off
                // keeps driving. The one exception to "Finish the match": after 0.1 s without a
                // computable command, holding the last would drive blind, so go neutral.
                if (faultsInRow >= MAX_FAULTS_HOLDING) {
                    try {
                        io.setNeutral();
                    } catch (Throwable ignored) {
                        // Already counted; nothing more to do this cycle.
                    }
                }
                java.util.concurrent.locks.LockSupport.parkNanos((long) (periodSeconds * 1e9));
            }
        }
        io.setNeutral();
        io.close();
    }

    /**
     * The main loop's request, or a controlled stop once unrenewed for {@link
     * #STALE_REQUEST_SECONDS}. Counted in cycles, not wall time, so the sim clock and a paused
     * debugger behave like the robot. Package-private for tests.
     */
    @SuppressWarnings("NonAtomicVolatileUpdate") // one writer: this thread
    DriveRequest freshRequest() {
        DriveRequest r = request;
        long seq = requestSeq;
        if (seq != seenRequestSeq) {
            seenRequestSeq = seq;
            cyclesSinceRequest = 0;
            return r;
        }
        if (cyclesSinceRequest < staleRequestCycles) {
            cyclesSinceRequest++;
            return r;
        }
        if (r.mode() != DriveRequest.Mode.VELOCITY) {
            return r; // neutral and X lock are already stops
        }
        staleRequestCycleCount++;
        return STOP;
    }

    /** From the measured wheels, or from rest if those are not finite. */
    private void resetGenerator() {
        boolean finite = true;
        for (int i = 0; i < mx.length; i++) {
            finite &= Double.isFinite(sample.velocity[i]) && Double.isFinite(sample.angle[i]);
        }
        if (finite) {
            resetPlanners(sample.velocity, sample.angle);
        } else {
            resetPlanners(zeros, zeros);
        }
    }

    // Both planners restart so either can take over at any time.
    private void resetPlanners(double[] velocity, double[] angle) {
        generator.reset(velocity, angle);
        limiter.reset(velocity, angle, frameHeading);
    }

    private static boolean finite(double[] a) {
        for (double v : a) {
            if (!Double.isFinite(v)) {
                return false;
            }
        }
        return true;
    }

    /** Package-private for tests. */
    @SuppressWarnings("NonAtomicVolatileUpdate") // one writer: this thread
    void computeTargets(DriveRequest r) {
        if (r.mode() == DriveRequest.Mode.VELOCITY
                && !(Double.isFinite(r.vx())
                        && Double.isFinite(r.vy())
                        && Double.isFinite(r.omega())
                        && Double.isFinite(r.headingOffset()))) {
            // A NaN must not reach the planner, where it would stay: stop and count it.
            nonFinite++;
            r = STOP;
        }
        int n = mx.length;
        double dt = lastTimestamp > 0 ? sample.timestamp - lastTimestamp : periodSeconds;
        if (!(dt > 1e-4 && dt < 0.05)) {
            dt = periodSeconds;
        }
        if (!haveTargets) {
            System.arraycopy(sample.angle, 0, lastTargetAngle, 0, n);
            haveTargets = true;
        }
        double turned = (sample.gyroOk ? sample.angularVelocityZWorld : lastOmega) * dt;
        if (Double.isFinite(turned)) {
            frameHeading = SwerveMath.angleModulus(frameHeading + turned);
        }
        double[] angle = sample.targetAngle;
        double[] velocity = sample.targetVelocity;
        System.arraycopy(lastTargetAngle, 0, angle, 0, n);
        java.util.Arrays.fill(wheelForce, 0.0);
        java.util.Arrays.fill(sample.wheelForce, 0.0);
        java.util.Arrays.fill(planForce, 0.0);
        // Wheels that can push: driven at the full rate.
        ModuleCommands cmd = commands;
        allPushing = true;
        for (int i = 0; i < n; i++) {
            pushing[i] = cmd.drive()[i] && !cmd.driveSlow()[i];
            allPushing &= pushing[i];
        }
        java.util.Arrays.fill(steerVelocity, 0.0);
        sample.setpointFraction = 1.0;
        // cos/sin of -heading (identity if robot-relative).
        double c = 1.0;
        double s = 0.0;

        // Current in every mode, so a gyro dropout right after the robot was pushed or spun
        // holds today's heading.
        if (r != lastSeenRequest) {
            lastSeenRequest = r;
            if (yawHoldRequests > 0) {
                yawHoldRequests--;
            }
        }
        boolean yawUsable = sample.gyroOk && yawHoldRequests == 0;
        if (yawUsable && r.useGyro()) {
            heldHeading = sample.yaw + r.headingOffset();
        }
        switch (r.mode()) {
            case NEUTRAL -> {
                System.arraycopy(sample.angle, 0, angle, 0, n);
                java.util.Arrays.fill(velocity, 0.0);
                resetPlanners(sample.velocity, sample.angle);
                lastOmega = sample.angularVelocityZWorld;
                io.setNeutral();
                return;
            }
            case X_LOCK -> {
                resetPlanners(sample.velocity, sample.angle);
                lastOmega = sample.angularVelocityZWorld;
                for (int i = 0; i < n; i++) {
                    angle[i] = Math.atan2(my[i], mx[i]);
                    velocity[i] = 0.0;
                }
            }
            case VELOCITY -> {
                double vx = r.vx();
                double vy = r.vy();
                if (r.fieldRelative()) {
                    // Gyro down: the main loop sends the odometry heading. Until it notices (up
                    // to ~0.1 s) the yaw is stale: hold the last fresh heading and advance it by
                    // the commanded turn rate.
                    double heading;
                    if (!r.useGyro()) {
                        heading = r.headingOffset();
                    } else if (yawUsable) {
                        heading = sample.yaw + r.headingOffset();
                    } else if (Double.isNaN(heldHeading)) {
                        heading = sample.yaw + r.headingOffset(); // no fresh yaw seen yet
                    } else {
                        heading = heldHeading + lastOmega * dt;
                    }
                    heldHeading = heading;
                    // Aim with the heading the robot will have when the modules get there.
                    if (r.useGyro() && sample.gyroOk) {
                        heading += sample.angularVelocityZWorld * rotationLookahead;
                    }
                    c = Math.cos(heading);
                    s = Math.sin(heading);
                    double rx = vx * c + vy * s;
                    double ry = -vx * s + vy * c;
                    vx = rx;
                    vy = ry;
                }
                double omega = r.omega();
                double maxOmega = r.maxAngularVelocity();
                if (Double.isFinite(maxOmega)) {
                    maxOmega = Math.max(0.0, maxOmega);
                    omega = Math.max(-maxOmega, Math.min(maxOmega, omega));
                }
                double maxAlpha = r.maxAngularAcceleration();
                if (Double.isFinite(maxAlpha)) {
                    // Small floor so it can always stop.
                    double step = Math.max(0.5, maxAlpha) * dt;
                    omega = Math.max(lastOmega - step, Math.min(lastOmega + step, omega));
                }
                lastOmega = omega;
                SwerveMath.discretize(vx, vy, omega, dt, chassis);
                // A request may lower the limits, never raise them.
                double topSpeed = limit(maxWheelVelocity, r.maxWheelVelocity(), 0.0);
                double topAccel = limit(maxDriveAcceleration, r.maxDriveAcceleration(), 0.5);
                if (useRobotAccelerationLimiter) {
                    limiter.setBusVoltage(busVoltage);
                    limiter.generate(
                            vx,
                            vy,
                            omega,
                            frameHeading,
                            dt,
                            topSpeed,
                            topAccel,
                            maxAngularAcceleration,
                            maxSteerVelocity,
                            maxSteerAcceleration,
                            pushing);
                    sample.setpointFraction = limiter.lastFraction();
                    if (finite(limiter.angle())
                            && finite(limiter.velocity())
                            && finite(limiter.steerVelocity())) {
                        System.arraycopy(limiter.angle(), 0, angle, 0, n);
                        System.arraycopy(limiter.velocity(), 0, velocity, 0, n);
                        System.arraycopy(limiter.steerVelocity(), 0, steerVelocity, 0, n);
                        DriveAccelerationFeedforward ff = accelerationFeedforward;
                        if (ff != null) {
                            ff.calculate(
                                    limiter.accelerationX(),
                                    limiter.accelerationY(),
                                    limiter.angularAcceleration(),
                                    angle,
                                    limiter.wheelAcceleration(),
                                    pushing,
                                    planForce);
                        }
                    } else {
                        // As for the generator below.
                        nonFinite++;
                        System.arraycopy(lastTargetAngle, 0, angle, 0, n);
                        java.util.Arrays.fill(velocity, 0.0);
                        java.util.Arrays.fill(steerVelocity, 0.0);
                        lastOmega = 0;
                        resetGenerator();
                    }
                } else if (useSetpointGenerator) {
                    generator.setBusVoltage(busVoltage);
                    generator.generate(
                            chassis[0],
                            chassis[1],
                            chassis[2],
                            dt,
                            topSpeed,
                            topAccel,
                            maxSteerVelocity,
                            maxSteerAcceleration,
                            pushing);
                    sample.setpointFraction = generator.lastFraction();
                    if (finite(generator.angle())
                            && finite(generator.velocity())
                            && finite(generator.steerVelocity())) {
                        System.arraycopy(generator.angle(), 0, angle, 0, n);
                        System.arraycopy(generator.velocity(), 0, velocity, 0, n);
                        System.arraycopy(generator.steerVelocity(), 0, steerVelocity, 0, n);
                        DriveAccelerationFeedforward ff = accelerationFeedforward;
                        if (ff != null) {
                            ff.calculate(
                                    generator.accelerationX(),
                                    generator.accelerationY(),
                                    generator.angularAcceleration(),
                                    angle,
                                    generator.wheelAcceleration(),
                                    pushing,
                                    planForce);
                        }
                    } else {
                        // A non-finite plan never recovers alone: hold the last angles at rest
                        // and replan from the measured wheels.
                        nonFinite++;
                        System.arraycopy(lastTargetAngle, 0, angle, 0, n);
                        java.util.Arrays.fill(velocity, 0.0);
                        java.util.Arrays.fill(steerVelocity, 0.0);
                        lastOmega = 0;
                        resetGenerator();
                    }
                } else {
                    SwerveMath.toSwerveModuleVelocities(
                            chassis[0], chassis[1], chassis[2], mx, my, velocity, angle);
                    desaturatePushing(velocity, topSpeed);
                }
            }
        }
        boolean planned = useSetpointGenerator || useRobotAccelerationLimiter;
        if (!(planned && r.mode() == DriveRequest.Mode.VELOCITY)) {
            // A planner already optimizes and cosine-scales; doing it again would scale twice.
            // Measured angle, or last target if its reading is stale.
            for (int i = 0; i < n; i++) {
                current[i] = sample.moduleOk[i] ? sample.angle[i] : lastTargetAngle[i];
            }
            SwerveMath.optimize(velocity, angle, current);
            SwerveMath.cosineScale(velocity, angle, current);
        }
        double[] fx = r.wheelForceFeedforwardX();
        double[] fy = r.wheelForceFeedforwardY();
        if (r.mode() == DriveRequest.Mode.VELOCITY && fx != null && fy != null) {
            double totalX = 0, totalY = 0, torque = 0;
            for (int i = 0; i < n; i++) {
                robotFx[i] = fx[i] * c + fy[i] * s;
                robotFy[i] = -fx[i] * s + fy[i] * c;
                totalX += robotFx[i];
                totalY += robotFy[i];
                torque += mx[i] * robotFy[i] - my[i] * robotFx[i];
            }
            if (!allPushing) {
                // Dead wheels give their share to the others.
                SwerveMath.distributeWrench(
                        totalX, totalY, torque, mx, my, pushing, robotFx, robotFy);
            }
            for (int i = 0; i < n; i++) {
                wheelForce[i] = robotFx[i] * Math.cos(angle[i]) + robotFy[i] * Math.sin(angle[i]);
            }
        } else {
            // The plan's own (0 without a planner).
            System.arraycopy(planForce, 0, wheelForce, 0, n);
        }
        System.arraycopy(wheelForce, 0, sample.wheelForce, 0, n);
        io.setModules(angle, velocity, steerVelocity, wheelForce, commands);
    }

    /** The lower of the configured and requested limits; NaN or larger is ignored. */
    private static double limit(double configured, double requested, double floor) {
        if (!Double.isFinite(requested) || requested >= configured) {
            return configured;
        }
        return Math.max(floor, requested);
    }

    // A free-rolling wheel may exceed top speed.
    private void desaturatePushing(double[] velocity, double max) {
        double top = 0;
        for (int i = 0; i < velocity.length; i++) {
            if (pushing[i]) {
                top = Math.max(top, Math.abs(velocity[i]));
            }
        }
        if (top > max && top > 1e-9) {
            double k = max / top;
            for (int i = 0; i < velocity.length; i++) {
                velocity[i] *= k;
            }
        }
    }

    SwerveSample sampleForTest() {
        return sample;
    }
}
