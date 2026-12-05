package frc.robot.subsystems.swerve;

import frc.robot.RunMode;
import frc.robot.config.Hardware;
import frc.spectrumLib.framework.DesktopSim;
import frc.spectrumLib.framework.RobotLoop;
import frc.spectrumLib.hardware.SimFaults;
import frc.spectrumLib.statemachine.WantedState;
import frc.spectrumLib.swerve.DriveRequest;
import frc.spectrumLib.swerve.HeadingHold;
import frc.spectrumLib.swerve.HeadingMemory;
import frc.spectrumLib.swerve.ModuleTrust;
import frc.spectrumLib.swerve.SampleQueue;
import frc.spectrumLib.swerve.SimulatedSwerve;
import frc.spectrumLib.swerve.SwerveIO;
import frc.spectrumLib.swerve.SwerveIOPhoenix;
import frc.spectrumLib.swerve.SwerveInputs;
import frc.spectrumLib.swerve.SwerveOdometry;
import frc.spectrumLib.swerve.SwerveSample;
import frc.spectrumLib.swerve.SwerveSimSpec;
import frc.spectrumLib.swerve.SwerveThread;
import frc.spectrumLib.telemetry.Alert;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.Units;
import org.wpilib.util.Alert.Level;

/**
 * The drivetrain: wanted states on the main loop, our 250 Hz swerve thread underneath. {@link
 * #updateInputs()} runs before the command scheduler; commands and OpModes {@link #request} states
 * every loop; {@link #applyWantedState()} runs after, resolves the newest ask ({@link
 * WantedState#resolve}) and sends the thread a {@link DriveRequest}.
 *
 * <p>Over 400 lines: the path from "what was asked" to "what the thread was sent", and its logging,
 * reads in one file.
 *
 * <p>Index: {@link State} | constructor | {@link #updateInputs} | {@link #applyWantedState} |
 * {@link #applyLimp} | commands | pose
 */
public final class Swerve implements Subsystem {
    public enum State {
        IDLE,
        TELEOP_DRIVE,
        X_LOCK,
        WHEEL_RADIUS_CHARACTERIZATION,
        /** From an auto or utility ({@link #driveRobotRelative}). */
        ROBOT_VELOCITY
    }

    private static final int MODULES = 4;

    /** Sim steer friction (N m per rad/s at the module), fitted to FM's real steer overshoot. */
    private static final double SIM_STEER_FRICTION = 0.3;

    /** Samples per main loop: 0.5 s at 250 Hz, so a long stall (GC, settings reload) loses none. */
    private static final int MAX_SAMPLES_PER_LOOP = 128;

    private static final int SWERVE_THREAD_PRIORITY = 1;

    private final ModuleTrust trust = new ModuleTrust("Swerve/Modules", MODULES);
    private final HeadingHold headingHold = new HeadingHold("Swerve/HeadingHold");
    private final boolean headingHoldEnabled = SwerveSettings.HEADING_HOLD.get();
    private final HeadingHold.Config headingHoldConfig =
            new HeadingHold.Config(
                    SwerveSettings.HEADING_HOLD_KP.get(),
                    SwerveSettings.HEADING_HOLD_MAX_CORRECTION.get(),
                    SwerveSettings.HEADING_HOLD_SETTLE_SECONDS.get(),
                    SwerveSettings.HEADING_HOLD_SETTLE_RATE.get(),
                    Math.toRadians(SwerveSettings.HEADING_HOLD_RELEASE_DEG.get()),
                    SwerveSettings.HEADING_HOLD_MIN_TRANSLATION.get());
    private final double[] velocityError = new double[MODULES];
    private final SwerveUtilities utilities;
    private double limitVelocity = Double.NaN;
    private double limitAcceleration = Double.NaN;
    private double limitOmega = Double.NaN;
    private double limitAlpha = Double.NaN;
    private final WantedState<State> state = new WantedState<>("Swerve", State.TELEOP_DRIVE);
    private final SwerveIO io;
    private final SwerveThread thread;
    private final SampleQueue queue;
    private final SwerveInputs inputs = new SwerveInputs(MODULES, MAX_SAMPLES_PER_LOOP);
    private final SwerveOdometry odometry;
    private final SimulatedSwerve sim;
    private final double maxDriveVelocity;
    private final double maxAngularVelocity;
    private final Alert disconnectedAlert = new Alert("", Level.HIGH);
    private static final String[] MODULE_NAMES = {"FL", "FR", "BL", "BR"};
    private String lastDegraded = "";
    private int sentModesVersion = -1;
    private final Alert threadFaultAlert = new Alert("", Level.HIGH);
    private final Alert droppedAlert = new Alert("", Level.MEDIUM);
    private long alertedDropped;
    private final Alert gyroAlert =
            new Alert("Swerve: Pigeon down, heading from wheels only", Level.HIGH);

    private double robotVx;
    private double robotVy;
    private double robotOmega;

    private DoubleSupplier teleopX = () -> 0;
    private DoubleSupplier teleopY = () -> 0;
    private DoubleSupplier teleopOmega = () -> 0;

    /** {@code simFaults} is sim only; {@code desktopSim} is null on the robot and in replay. */
    public Swerve(SimFaults simFaults, DesktopSim desktopSim) {
        this.simFaults = simFaults;
        double half = SwerveSettings.TRACK.get() / 2;
        double[] mx = {half, half, -half, -half};
        double[] my = {half, -half, half, -half};
        moduleX = mx;
        moduleY = my;
        maxDriveVelocity = SwerveSettings.MAX_DRIVE_VELOCITY.get();
        maxAngularVelocity = SwerveSettings.MAX_ANGULAR_VELOCITY.get();
        odometry = new SwerveOdometry(mx, my);
        queue = new SampleQueue(2 * MAX_SAMPLES_PER_LOOP, MODULES);
        if (RunMode.hasHardware()) {
            sim =
                    desktopSim != null
                            ? desktopSim.swerve(
                                    SwerveConfigs.phoenix(MODULES),
                                    new SwerveSimSpec(
                                            "Falcon500FOC",
                                            "Falcon500FOC",
                                            SwerveSettings.robotMassKg(),
                                            SwerveSettings.TIRE_FRICTION.get(),
                                            0.004,
                                            SIM_STEER_FRICTION,
                                            mx,
                                            my,
                                            // Nominal size, so a wrong wheelRadius shows as error.
                                            Hardware.MK4iL2.NOMINAL_WHEEL_RADIUS_METERS,
                                            Units.inchesToMeters(
                                                    SwerveSettings.COG_HEIGHT_INCHES.get()),
                                            Units.inchesToMeters(
                                                    SwerveSettings.BUMPER_LENGTH_INCHES.get()),
                                            Units.inchesToMeters(
                                                    SwerveSettings.BUMPER_WIDTH_INCHES.get())),
                                    simFaults)
                            : null;
            io =
                    sim != null
                            ? sim.io()
                            : new SwerveIOPhoenix(SwerveConfigs.phoenix(MODULES), simFaults);
        } else {
            sim = null;
            io = SwerveIO.NONE;
        }
        utilities = new SwerveUtilities(io, mx, my);
        // Heading saved before a code restart, as inputs.
        HeadingMemory memory =
                new HeadingMemory(RunMode.CURRENT == RunMode.Mode.REAL ? HEADING_FILE : null);
        HeadingMemory.Saved saved = memory.load();
        if (saved != null) {
            inputs.restoreYawOffset = saved.yawOffset();
            inputs.restoreYaw = saved.yaw();
            inputs.restoreAgeSeconds = saved.ageSeconds();
        }
        fieldHeading = new FieldHeading(odometry, memory, headingHold::reset);
        thread =
                new SwerveThread(
                        io,
                        queue,
                        mx,
                        my,
                        SwerveSettings.MAX_WHEEL_VELOCITY.get(),
                        1.0 / SwerveSettings.LOOP_HZ.get(),
                        RunMode.CURRENT == RunMode.Mode.REAL ? SWERVE_THREAD_PRIORITY : 0);
        thread.setRotationLookahead(SwerveSettings.ROTATION_LOOKAHEAD.get());
        thread.setSetpointGenerator(
                SwerveSettings.SETPOINT_GENERATOR.get(),
                SwerveConfigs.plannedAccelerationLimit(),
                SwerveSettings.MAX_STEER_VELOCITY.get(),
                SwerveSettings.MAX_STEER_ACCELERATION.get());
        thread.setRobotAccelerationLimiter(
                SwerveSettings.robotAccelerationLimit(),
                SwerveConfigs.plannedAngularAccelerationLimit(mx, my));
        thread.setMotorLimit(SwerveConfigs.motorLimit(mx.length));
        thread.setAccelerationFeedforward(SwerveConfigs.accelerationFeedforward(mx, my));
        SwerveConfigs.logTraction(mx, my);
        threadWatch = new SwerveThreadWatch(thread, io.hasHardware());
        if (io.hasHardware()) {
            thread.start();
        }
    }

    /** Memory-backed, so it is gone after power-off (see {@link HeadingMemory}). */
    private static final java.nio.file.Path HEADING_FILE =
            java.nio.file.Path.of("/dev/shm/miniswerve-field-heading");

    private final FieldHeading fieldHeading;
    private final SwerveThreadWatch threadWatch;

    /**
     * Each 250 Hz sample in order, with odometry's heading (rad, unmoved by field-centric
     * re-zeroing) and whether it came from the gyro.
     */
    public interface SampleListener {
        void accept(SwerveSample sample, double heading, boolean fromGyro);
    }

    private SampleListener sampleListener;
    private final SimFaults simFaults;
    private final double[] moduleX;
    private final double[] moduleY;

    public void setSampleListener(SampleListener listener) {
        sampleListener = listener;
    }

    /** Module positions from the robot's center (m), FL FR BL BR. */
    public Translation2d[] moduleLocations() {
        Translation2d[] out = new Translation2d[moduleX.length];
        for (int i = 0; i < moduleX.length; i++) {
            out[i] = new Translation2d(moduleX[i], moduleY[i]);
        }
        return out;
    }

    /** Stick suppliers, -1..1: field x, field y, rotation. */
    public void setTeleopInputs(DoubleSupplier x, DoubleSupplier y, DoubleSupplier omega) {
        teleopX = x;
        teleopY = y;
        teleopOmega = omega;
    }

    /** Main loop, before the scheduler. */
    public void updateInputs() {
        if (io.hasHardware()) {
            inputs.count = queue.drainTo(inputs.samples);
            inputs.droppedSamples = queue.dropped();
            inputs.threadFaults = thread.faults();
            inputs.lastThreadFault = thread.lastFault();
            inputs.staleCycles = thread.staleCycles();
            inputs.rejectedJumps = thread.rejectedJumps();
            inputs.threadCycles = thread.cycles();
            inputs.threadAlive = thread.alive();
            inputs.staleRequestCycles = thread.staleRequestCycles();
            inputs.nonFiniteDropped = thread.nonFinite();
            if (simFaults != null && simFaults.consumeReset("Code/SwerveThread")) {
                thread.dieForSim(); // as if it had died
            }
            if (RobotLoop.everySeconds(0.1)) {
                io.updateHealth(inputs.health);
            }
        }
        Logger.processInputs("Swerve", inputs);
        threadWatch.update(inputs);
        thread.setBusVoltage(inputs.health.supplyVoltage);
        trust.update(inputs.health);
        if (trust.version() != sentModesVersion) {
            sentModesVersion = trust.version();
            thread.setModuleCommands(trust.commands());
        }
        if (io.hasHardware() && RobotLoop.everySeconds(0.5)) {
            // A device that rebooted or missed its config comes back on its own.
            io.retryFailedConfigs();
        }
        for (int s = 0; s < inputs.count; s++) {
            var sample = inputs.samples[s];
            odometry.update(sample, gyroOk() && sample.gyroOk, trust.weights(sample));
            if (sampleListener != null) {
                // Without re-zeroing jumps, which a pose estimator would read as turning.
                sampleListener.accept(
                        sample,
                        odometry.heading() - fieldHeading.resets(),
                        gyroOk() && sample.gyroOk);
            }
        }
        fieldHeading.update(
                inputs,
                gyroOk(),
                RobotState.isEnabled(),
                io.hasHardware() && RobotLoop.everySeconds(0.1));
        utilities.update(
                inputs,
                RobotState.isEnabled(),
                state.current() == State.WHEEL_RADIUS_CHARACTERIZATION,
                RobotLoop.periodSeconds());
        logOutputs();
    }

    /** Main loop, after the scheduler. */
    public void applyWantedState() {
        State wanted = state.resolve();
        DriveRequest request =
                switch (wanted) {
                    case IDLE -> DriveRequest.NEUTRAL;
                    case X_LOCK -> DriveRequest.X_LOCK;
                    case WHEEL_RADIUS_CHARACTERIZATION ->
                            DriveRequest.velocity(
                                    0, 0, SwerveSettings.WHEEL_RADIUS_SPIN.get(), false, 0, true);
                    case ROBOT_VELOCITY ->
                            DriveRequest.velocity(robotVx, robotVy, robotOmega, false, 0, true);
                    // Sticks drive only in teleop.
                    case TELEOP_DRIVE -> {
                        if (!RobotState.isTeleop()) {
                            yield DriveRequest.NEUTRAL;
                        }
                        // Sticks are in the driver's frame.
                        double fwd = operatorForwardDirection();
                        double x = teleopX.getAsDouble() * maxDriveVelocity;
                        double y = teleopY.getAsDouble() * maxDriveVelocity;
                        double turn = teleopOmega.getAsDouble();
                        double omega = turn * maxAngularVelocity;
                        // Always computed and logged; added only when enabled.
                        double hold =
                                headingHold.calculate(
                                        headingHoldConfig,
                                        Math.abs(turn) > 0.02,
                                        Math.hypot(x, y),
                                        odometry.heading(),
                                        lastYawRate(),
                                        RobotLoop.periodSeconds());
                        if (headingHoldEnabled) {
                            omega += hold;
                        }

                        yield DriveRequest.velocity(
                                x * Math.cos(fwd) - y * Math.sin(fwd),
                                x * Math.sin(fwd) + y * Math.cos(fwd),
                                omega,
                                true,
                                gyroOk() ? odometry.yawOffset() : odometry.heading(),
                                gyroOk());
                    }
                };
        if (RobotState.isDisabled()) {
            // Neutral keeps the thread's plan on the real wheels, so enabling with a stick
            // pushed ramps up from rest.
            request = DriveRequest.NEUTRAL;
        }
        if (Double.isFinite(limitVelocity)
                || Double.isFinite(limitAcceleration)
                || Double.isFinite(limitOmega)
                || Double.isFinite(limitAlpha)) {
            request = request.withLimits(limitVelocity, limitAcceleration, limitOmega, limitAlpha);
        }
        // Forward, left (m/s), CCW (rad/s).
        Logger.recordOutput(
                "Swerve/Request/RobotVelocity", new double[] {robotVx, robotVy, robotOmega});
        // This cycle's lowered limits: speed (m/s), acceleration (m/s^2), turn rate (rad/s),
        // turn acceleration (rad/s^2); NaN means configured.
        Logger.recordOutput(
                "Swerve/Request/Limits",
                new double[] {limitVelocity, limitAcceleration, limitOmega, limitAlpha});
        limitVelocity = Double.NaN;
        limitAcceleration = Double.NaN;
        limitOmega = Double.NaN;
        limitAlpha = Double.NaN;
        thread.setRequest(request);
        state.setCurrent(wanted);
        // vx, vy (m/s), omega (rad/s).
        Logger.recordOutput("Swerve/Request/Mode", request.mode());
        Logger.recordOutput("Swerve/Request/Velocity", requestVelocity(request));
    }

    /**
     * Sticks to wheels with no other dependency, for when {@link #applyWantedState} throws:
     * robot-relative, no heading hold, no limits, nothing from odometry. Neutral outside teleop.
     */
    public void applyLimp() {
        DriveRequest request = DriveRequest.NEUTRAL;
        if (RobotState.isTeleop() && RobotState.isEnabled()) {
            request =
                    DriveRequest.velocity(
                            teleopX.getAsDouble() * maxDriveVelocity,
                            teleopY.getAsDouble() * maxDriveVelocity,
                            teleopOmega.getAsDouble() * maxAngularVelocity,
                            false,
                            0,
                            true);
        }
        thread.setRequest(request);
        Logger.recordOutput("Swerve/Request/Mode", request.mode());
        Logger.recordOutput("Swerve/Request/Velocity", requestVelocity(request));
    }

    private final double[] requestVelocityLog = new double[3];

    private double[] requestVelocity(DriveRequest r) {
        requestVelocityLog[0] = r.vx();
        requestVelocityLog[1] = r.vy();
        requestVelocityLog[2] = r.omega();
        return requestVelocityLog;
    }

    /** Battery voltage at the drive motors (V); 0 when none is reporting. */
    public double supplyVoltage() {
        return inputs.health.supplyVoltage;
    }

    /** Display only: roll and pitch from the Pigeon (flat if not connected), height always 0. */
    public Pose3d pose3d(Pose2d pose) {
        return new Pose3d(
                pose.getX(),
                pose.getY(),
                0.0,
                new Rotation3d(
                        inputs.health.roll, inputs.health.pitch, pose.getRotation().getRadians()));
    }

    private boolean gyroOk() {
        return inputs.health.pigeonConnected;
    }

    /** Yaw rate (rad/s): the gyro's when good, else the wheels' estimate. */
    private double lastYawRate() {
        if (inputs.count > 0 && gyroOk() && inputs.samples[inputs.count - 1].gyroOk) {
            return inputs.samples[inputs.count - 1].angularVelocityZWorld;
        }
        return odometry.robotVelocity()[2];
    }

    private void logOutputs() {
        // False: computed and logged only.
        Logger.recordOutput("Swerve/HeadingHold/Applied", headingHoldEnabled);
        if (inputs.count > 0) {
            var last = inputs.samples[inputs.count - 1];
            for (int i = 0; i < MODULES; i++) {
                velocityError[i] = last.targetVelocity[i] - last.velocity[i];
            }
            // Commanded minus measured wheel speed (m/s): slip or a weak module.
            Logger.recordOutput("Swerve/Modules/VelocityError", velocityError);
        }
        // Disagreement with the fitted motion over the last sample (m).
        Logger.recordOutput("Swerve/Modules/Slip", odometry.moduleSlip());
        Logger.recordOutput("Swerve/Odometry/ModulesUsed", odometry.modulesUsed());
        // Robot frame: vx, vy (m/s), omega (rad/s). Compare with Swerve/Request/Velocity.
        Logger.recordOutput("Swerve/Odometry/RobotVelocity", odometry.robotVelocity());
        Pose2d odometryPose =
                new Pose2d(
                        odometry.x(),
                        odometry.y(),
                        org.wpilib.math.geometry.Rotation2d.fromRadians(odometry.heading()));
        Logger.recordOutput("Swerve/Odometry/Pose", odometryPose);
        // Tilted by the Pigeon's roll and pitch, for AdvantageScope's 3D field.
        Logger.recordOutput("Swerve/Odometry/Pose3d", pose3d(odometryPose));
        // RMS module disagreement over the last sample (m).
        Logger.recordOutput("Swerve/Odometry/Slip", odometry.slip());
        // False: heading from the wheels.
        Logger.recordOutput("Swerve/Odometry/UsedGyro", odometry.usedGyro());
        String degraded = trust.degradedSummary(MODULE_NAMES);
        if (!degraded.equals(lastDegraded)) {
            lastDegraded = degraded;
            disconnectedAlert.setText("Swerve degraded, still driving: " + degraded);
        }
        disconnectedAlert.set(!degraded.isEmpty());
        if (inputs.droppedSamples != alertedDropped) {
            alertedDropped = inputs.droppedSamples;
            droppedAlert.setText(
                    "Swerve samples dropped (main loop stalled): " + inputs.droppedSamples);
        }
        droppedAlert.set(inputs.droppedSamples > 0);
        if (inputs.threadFaults > 0 && !threadFaultAlert.get()) {
            threadFaultAlert.setText("Swerve thread faults: " + inputs.lastThreadFault);
        }
        threadFaultAlert.set(inputs.threadFaults > 0);
        gyroAlert.set(!gyroOk());
        if (sim != null) {
            sim.logTruth(odometry.x(), odometry.y());
        }
    }

    /**
     * Lowers the limits for this cycle only (NaN keeps the configured value); call every loop while
     * needed, such as while an elevator is raised. The lowest call in a loop wins. Calls made in a
     * command's execute apply from the next loop. Acceleration is clamped at 0.5 m/s^2 so the robot
     * can still slow down.
     *
     * @param maxWheelVelocity m/s
     * @param maxDriveAcceleration m/s^2
     * @param maxAngularVelocity rad/s
     * @param maxAngularAcceleration rad/s^2 (clamped at 0.5 so it can stop)
     */
    public void limitDrive(
            double maxWheelVelocity,
            double maxDriveAcceleration,
            double maxAngularVelocity,
            double maxAngularAcceleration) {
        limitVelocity = lower(limitVelocity, maxWheelVelocity);
        limitAcceleration = lower(limitAcceleration, maxDriveAcceleration);
        limitOmega = lower(limitOmega, maxAngularVelocity);
        limitAlpha = lower(limitAlpha, maxAngularAcceleration);
    }

    private static double lower(double a, double b) {
        if (!Double.isFinite(a)) {
            return b;
        }
        return Double.isFinite(b) ? Math.min(a, b) : a;
    }

    /**
     * Spins in place while scheduled, logs the wheel radius (Swerve/WheelRadius/Estimate) and
     * prints it when done. Run on carpet, then copy it into setting swerve/wheelRadius.
     */
    public Command characterizeWheelRadius() {
        String name = "wheelRadius";
        return Commands.runEnd(
                        () -> state.request(State.WHEEL_RADIUS_CHARACTERIZATION, name),
                        () -> {
                            state.release(name);
                            System.out.println(
                                    "Swerve wheel radius estimate: "
                                            + utilities.wheelRadiusEstimate()
                                            + " m (setting swerve/wheelRadius is "
                                            + SwerveSettings.WHEEL_RADIUS.get()
                                            + ")");
                        })
                .withName("Swerve.CharacterizeWheelRadius");
    }

    /**
     * Drives robot-relative until {@link #stopRobotRelative}. Call every loop; the newest wins.
     *
     * @param vx forward, m/s
     * @param vy left, m/s
     * @param omega counterclockwise, rad/s
     */
    public void driveRobotRelative(double vx, double vy, double omega, String requester) {
        robotVx = vx;
        robotVy = vy;
        robotOmega = omega;
        state.request(State.ROBOT_VELOCITY, requester);
    }

    /** Releases {@link #driveRobotRelative}; not calling it for a loop releases it too. */
    public void stopRobotRelative(String requester) {
        robotVx = 0;
        robotVy = 0;
        robotOmega = 0;
        state.release(requester);
    }

    /** Call every loop the state is wanted. See {@link WantedState}. */
    public void request(State s, String requester) {
        state.request(s, requester);
    }

    /**
     * Asks for a state every loop while scheduled, then releases it. It does not require the
     * swerve: holders overlap, the newest wins, and when it ends the swerve goes back to the one
     * before it.
     */
    public Command hold(State s, String name) {
        return Commands.runEnd(() -> state.request(s, name), () -> state.release(name))
                .withName("Swerve." + name);
    }

    /** The field heading (rad) that is "away from the driver"; see {@link FieldHeading}. */
    public double operatorForwardDirection() {
        return fieldHeading.operatorForward();
    }

    /** The way the robot faces now becomes "away from the driver", without moving the pose. */
    public void seedFieldCentric() {
        fieldHeading.seed();
    }
}
