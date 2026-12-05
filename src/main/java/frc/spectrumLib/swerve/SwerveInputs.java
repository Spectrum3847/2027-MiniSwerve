package frc.spectrumLib.swerve;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

/**
 * Everything the drivetrain logic reads, as AdvantageKit inputs: the 250 Hz samples drained this
 * main loop (flattened, sample-major: {@code [s * modules + m]}) and the slow health readings.
 * Replay restores both.
 *
 * <p>Just over 400 lines: one logged table, with toLog and fromLog kept side by side.
 *
 * <p>Index: {@link #samples} | {@link #toLog} | {@link #fromLog}
 */
public final class SwerveInputs implements LoggableInputs {
    private final int modules;

    /** Only the first {@link #count} are valid. */
    public final SwerveSample[] samples;

    public int count;
    public final SwerveHealth health;

    public long droppedSamples;

    public long threadFaults;

    public String lastThreadFault = "";

    /** Logged only: stale modules are planned from their last target. */
    public long staleCycles;

    public long rejectedJumps;

    /** {@link HeadingMemory} values: offset (rad), yaw (rad), age at boot (s). NaN: none. */
    public double restoreYawOffset = Double.NaN;

    public double restoreYaw = Double.NaN;
    public double restoreAgeSeconds = Double.NaN;

    public long threadCycles;

    public boolean threadAlive = true;

    public long staleRequestCycles;

    public long nonFiniteDropped;

    public SwerveInputs(int modules, int maxSamplesPerLoop) {
        this.modules = modules;
        samples = new SwerveSample[maxSamplesPerLoop];
        for (int i = 0; i < samples.length; i++) {
            samples[i] = new SwerveSample(modules);
        }
        health = new SwerveHealth(modules);
    }

    private static final class LogArrays {
        final double[] ts;
        final double[] yaw;
        final double[] yawRate;
        final boolean[] good;
        final boolean[] gyroOk;
        final double[] fraction;
        final boolean[] moduleOk;
        final double[] distance;
        final double[] velocity;
        final double[] angle;
        final double[] targetAngle;
        final double[] targetVelocity;
        final double[] wheelForce;
        final double[] driveCurrent;
        final double[] driveVoltage;
        final double[] steerCurrent;
        final double[] acceleration;

        LogArrays(int n, int modules) {
            ts = new double[n];
            yaw = new double[n];
            yawRate = new double[n];
            good = new boolean[n];
            gyroOk = new boolean[n];
            fraction = new double[n];
            moduleOk = new boolean[n * modules];
            distance = new double[n * modules];
            velocity = new double[n * modules];
            angle = new double[n * modules];
            targetAngle = new double[n * modules];
            targetVelocity = new double[n * modules];
            wheelForce = new double[n * modules];
            driveCurrent = new double[n * modules];
            driveVoltage = new double[n * modules];
            steerCurrent = new double[n * modules];
            acceleration = new double[n * 3];
        }
    }

    // Logged arrays must match this loop's sample count: one set per count, reused.
    private LogArrays[] byCount;

    // Main thread only: runs inside Logger.processInputs.
    @Override
    public void toLog(LogTable t) {
        int n = count;
        if (byCount == null) {
            byCount = new LogArrays[samples.length + 1];
        }
        if (byCount[n] == null) {
            byCount[n] = new LogArrays(n, modules);
        }
        LogArrays a = byCount[n];
        double[] ts = a.ts;
        double[] yaw = a.yaw;
        double[] yawRate = a.yawRate;
        boolean[] good = a.good;
        boolean[] gyroOk = a.gyroOk;
        double[] fraction = a.fraction;
        boolean[] moduleOk = a.moduleOk;
        double[] distance = a.distance;
        double[] velocity = a.velocity;
        double[] angle = a.angle;
        double[] targetAngle = a.targetAngle;
        double[] targetVelocity = a.targetVelocity;
        double[] wheelForce = a.wheelForce;
        for (int s = 0; s < n; s++) {
            SwerveSample x = samples[s];
            ts[s] = x.timestamp;
            yaw[s] = x.yaw;
            yawRate[s] = x.angularVelocityZWorld;
            good[s] = x.allGood;
            gyroOk[s] = x.gyroOk;
            fraction[s] = x.setpointFraction;
            System.arraycopy(x.moduleOk, 0, moduleOk, s * modules, modules);
            System.arraycopy(x.distance, 0, distance, s * modules, modules);
            System.arraycopy(x.velocity, 0, velocity, s * modules, modules);
            System.arraycopy(x.angle, 0, angle, s * modules, modules);
            System.arraycopy(x.targetAngle, 0, targetAngle, s * modules, modules);
            System.arraycopy(x.targetVelocity, 0, targetVelocity, s * modules, modules);
            System.arraycopy(x.wheelForce, 0, wheelForce, s * modules, modules);
            System.arraycopy(x.driveCurrent, 0, a.driveCurrent, s * modules, modules);
            System.arraycopy(x.driveVoltage, 0, a.driveVoltage, s * modules, modules);
            System.arraycopy(x.steerCurrent, 0, a.steerCurrent, s * modules, modules);
            a.acceleration[s * 3] = x.accelerationX;
            a.acceleration[s * 3 + 1] = x.accelerationY;
            a.acceleration[s * 3 + 2] = x.accelerationZ;
        }
        // Sample arrays are [sample * modules + module]. Units in parentheses.
        // (s)
        t.put("Samples/Timestamp", ts);
        // (rad, continuous)
        t.put("Samples/Yaw", yaw);
        // (rad/s)
        t.put("Samples/AngularVelocityZWorld", yawRate);
        t.put("Samples/AllGood", good);
        t.put("Samples/GyroOk", gyroOk);
        // 1 = not limited
        t.put("Samples/SetpointFraction", fraction);
        t.put("Samples/ModuleOk", moduleOk);
        // (m)
        t.put("Samples/Distance", distance);
        // (m/s)
        t.put("Samples/Velocity", velocity);
        // (rad)
        t.put("Samples/Angle", angle);
        // (rad)
        t.put("Samples/TargetAngle", targetAngle);
        // (m/s)
        t.put("Samples/TargetVelocity", targetVelocity);
        // Along each wheel (N)
        t.put("Samples/WheelForce", wheelForce);
        // Torque current (A, signed)
        t.put("Samples/DriveCurrent", a.driveCurrent);
        // (V, signed)
        t.put("Samples/DriveVoltage", a.driveVoltage);
        // Torque current (A, signed)
        t.put("Samples/SteerCurrent", a.steerCurrent);
        // x, y, z per sample [sample * 3 + axis] (m/s^2, gravity included)
        t.put("Samples/Acceleration", a.acceleration);

        SwerveHealth h = health;
        // Per-module arrays are FL FR BL BR.
        t.put("Health/DriveConnected", h.driveConnected);
        t.put("Health/SteerConnected", h.steerConnected);
        t.put("Health/EncoderConnected", h.encoderConnected);
        t.put("Health/PigeonConnected", h.pigeonConnected);
        // (rad, WPILib Rotation3d)
        t.put("Health/Roll", h.roll);
        t.put("Health/Pitch", h.pitch);
        t.put("Health/TiltOk", h.tiltOk);
        t.put("Health/DriveConfigured", h.driveConfigured);
        t.put("Health/SteerConfigured", h.steerConfigured);
        t.put("Health/EncoderConfigured", h.encoderConfigured);
        t.put("Health/FusedOk", h.fusedOk);
        t.put("Health/FusedOutOfSync", h.fusedOutOfSync);
        t.put("Health/RemoteSensorInvalid", h.remoteSensorInvalid);
        t.put("Health/MagnetOk", h.magnetOk);
        t.put("Health/MagnetHealth", h.magnetHealth);
        t.put("Health/Timesync", h.timesync);
        t.put("Health/DeviceResets", h.deviceResets);
        t.put("Health/SteerResets", h.steerResets);
        t.put("Health/SignalsSet", h.signalsSet);
        // false: coast
        t.put("Health/DriveBrake", h.driveBrake);
        t.put("Health/SteerBrake", h.steerBrake);
        // Bit masks, bits as SwerveStickyFaults.STEER_BITS / ENCODER_BITS
        t.put("Health/SteerSticky", h.steerSticky);
        t.put("Health/EncoderSticky", h.encoderSticky);
        t.put("Health/StickyClear", h.stickyClear);
        t.put("Health/DriveFirmware", h.driveFirmware);
        t.put("Health/SteerFirmware", h.steerFirmware);
        t.put("Health/EncoderFirmware", h.encoderFirmware);
        t.put("Health/PigeonFirmware", h.pigeonFirmware);
        t.put("Thread/StaleCycles", staleCycles);
        // (A)
        t.put("Health/DriveStatorCurrent", h.driveStatorCurrent);
        t.put("Health/SteerStatorCurrent", h.steerStatorCurrent);
        t.put("Health/DriveSupplyCurrent", h.driveSupplyCurrent);
        t.put("Health/SteerSupplyCurrent", h.steerSupplyCurrent);
        // (C)
        t.put("Health/DriveDeviceTemp", h.driveDeviceTemp);
        t.put("Health/SteerDeviceTemp", h.steerDeviceTemp);
        // (V)
        t.put("Health/SupplyVoltage", h.supplyVoltage);
        t.put("Health/DriveSupplyVoltage", h.driveSupplyVoltage);
        t.put("Health/SteerSupplyVoltage", h.steerSupplyVoltage);
        t.put("Thread/DroppedSamples", droppedSamples);
        t.put("Thread/Faults", threadFaults);
        t.put("Thread/RejectedJumps", rejectedJumps);
        t.put("Thread/LastFault", lastThreadFault);
        // NaN if none
        t.put("Restore/YawOffset", restoreYawOffset);
        t.put("Restore/Yaw", restoreYaw);
        // (s)
        t.put("Restore/AgeSeconds", restoreAgeSeconds);
        t.put("Thread/Cycles", threadCycles);
        // false: ended and being restarted
        t.put("Thread/Alive", threadAlive);
        t.put("Thread/StaleRequestCycles", staleRequestCycles);
        // NaN or infinite
        t.put("Thread/NonFiniteDropped", nonFiniteDropped);
    }

    @Override
    public void fromLog(LogTable t) {
        double[] ts = t.get("Samples/Timestamp", new double[0]);
        int n = Math.min(ts.length, samples.length);
        double[] yaw = t.get("Samples/Yaw", new double[n]);
        double[] yawRate = t.get("Samples/AngularVelocityZWorld", new double[n]);
        boolean[] good = t.get("Samples/AllGood", new boolean[n]);
        boolean[] gyroOk = t.get("Samples/GyroOk", good);
        double[] fraction = t.get("Samples/SetpointFraction", new double[n]);
        boolean[] moduleOk = t.get("Samples/ModuleOk", new boolean[n * modules]);
        double[] distance = t.get("Samples/Distance", new double[n * modules]);
        double[] velocity = t.get("Samples/Velocity", new double[n * modules]);
        double[] angle = t.get("Samples/Angle", new double[n * modules]);
        double[] targetAngle = t.get("Samples/TargetAngle", new double[n * modules]);
        double[] targetVelocity = t.get("Samples/TargetVelocity", new double[n * modules]);
        double[] wheelForce = t.get("Samples/WheelForce", new double[n * modules]);
        double[] driveCurrent = t.get("Samples/DriveCurrent", new double[n * modules]);
        double[] driveVoltage = t.get("Samples/DriveVoltage", new double[n * modules]);
        double[] steerCurrent = t.get("Samples/SteerCurrent", new double[n * modules]);
        double[] acceleration = t.get("Samples/Acceleration", new double[n * 3]);
        for (int s = 0; s < n; s++) {
            SwerveSample x = samples[s];
            x.timestamp = ts[s];
            x.yaw = yaw[s];
            x.angularVelocityZWorld = yawRate[s];
            x.allGood = good[s];
            x.gyroOk = gyroOk[s];
            x.setpointFraction = s < fraction.length ? fraction[s] : 1.0;
            System.arraycopy(moduleOk, s * modules, x.moduleOk, 0, modules);
            System.arraycopy(distance, s * modules, x.distance, 0, modules);
            System.arraycopy(velocity, s * modules, x.velocity, 0, modules);
            System.arraycopy(angle, s * modules, x.angle, 0, modules);
            System.arraycopy(targetAngle, s * modules, x.targetAngle, 0, modules);
            System.arraycopy(targetVelocity, s * modules, x.targetVelocity, 0, modules);
            if (wheelForce.length >= (s + 1) * modules) { // absent in older logs
                System.arraycopy(wheelForce, s * modules, x.wheelForce, 0, modules);
            }
            if (driveCurrent.length >= (s + 1) * modules
                    && driveVoltage.length >= (s + 1) * modules
                    && steerCurrent.length >= (s + 1) * modules
                    && acceleration.length >= (s + 1) * 3) {
                System.arraycopy(driveCurrent, s * modules, x.driveCurrent, 0, modules);
                System.arraycopy(driveVoltage, s * modules, x.driveVoltage, 0, modules);
                System.arraycopy(steerCurrent, s * modules, x.steerCurrent, 0, modules);
                x.accelerationX = acceleration[s * 3];
                x.accelerationY = acceleration[s * 3 + 1];
                x.accelerationZ = acceleration[s * 3 + 2];
            }
        }
        count = n;

        SwerveHealth h = health;
        copy(t.get("Health/DriveConnected", h.driveConnected), h.driveConnected);
        copy(t.get("Health/SteerConnected", h.steerConnected), h.steerConnected);
        copy(t.get("Health/EncoderConnected", h.encoderConnected), h.encoderConnected);
        h.pigeonConnected = t.get("Health/PigeonConnected", h.pigeonConnected);
        h.roll = t.get("Health/Roll", h.roll);
        h.pitch = t.get("Health/Pitch", h.pitch);
        h.tiltOk = t.get("Health/TiltOk", h.tiltOk);
        copy(t.get("Health/DriveConfigured", h.driveConfigured), h.driveConfigured);
        copy(t.get("Health/SteerConfigured", h.steerConfigured), h.steerConfigured);
        copy(t.get("Health/EncoderConfigured", h.encoderConfigured), h.encoderConfigured);
        copy(t.get("Health/FusedOk", h.fusedOk), h.fusedOk);
        copy(t.get("Health/FusedOutOfSync", h.fusedOutOfSync), h.fusedOutOfSync);
        copy(t.get("Health/RemoteSensorInvalid", h.remoteSensorInvalid), h.remoteSensorInvalid);
        copy(t.get("Health/MagnetOk", h.magnetOk), h.magnetOk);
        copy(t.get("Health/MagnetHealth", h.magnetHealth), h.magnetHealth);
        h.timesync = t.get("Health/Timesync", h.timesync);
        h.driveBrake = t.get("Health/DriveBrake", h.driveBrake);
        h.steerBrake = t.get("Health/SteerBrake", h.steerBrake);
        copy(t.get("Health/SteerSticky", h.steerSticky), h.steerSticky);
        copy(t.get("Health/EncoderSticky", h.encoderSticky), h.encoderSticky);
        h.stickyClear = t.get("Health/StickyClear", h.stickyClear);
        copy(t.get("Health/DriveFirmware", h.driveFirmware), h.driveFirmware);
        copy(t.get("Health/SteerFirmware", h.steerFirmware), h.steerFirmware);
        copy(t.get("Health/EncoderFirmware", h.encoderFirmware), h.encoderFirmware);
        h.pigeonFirmware = t.get("Health/PigeonFirmware", h.pigeonFirmware);
        h.deviceResets = t.get("Health/DeviceResets", h.deviceResets);
        long[] steerResets = t.get("Health/SteerResets", h.steerResets);
        System.arraycopy(steerResets, 0, h.steerResets, 0, Math.min(steerResets.length, modules));
        h.signalsSet = t.get("Health/SignalsSet", h.signalsSet);
        staleCycles = t.get("Thread/StaleCycles", staleCycles);
        copy(t.get("Health/DriveStatorCurrent", h.driveStatorCurrent), h.driveStatorCurrent);
        copy(t.get("Health/SteerStatorCurrent", h.steerStatorCurrent), h.steerStatorCurrent);
        copy(t.get("Health/DriveSupplyCurrent", h.driveSupplyCurrent), h.driveSupplyCurrent);
        copy(t.get("Health/SteerSupplyCurrent", h.steerSupplyCurrent), h.steerSupplyCurrent);
        copy(t.get("Health/DriveDeviceTemp", h.driveDeviceTemp), h.driveDeviceTemp);
        copy(t.get("Health/SteerDeviceTemp", h.steerDeviceTemp), h.steerDeviceTemp);
        h.supplyVoltage = t.get("Health/SupplyVoltage", h.supplyVoltage);
        copy(t.get("Health/DriveSupplyVoltage", h.driveSupplyVoltage), h.driveSupplyVoltage);
        copy(t.get("Health/SteerSupplyVoltage", h.steerSupplyVoltage), h.steerSupplyVoltage);
        droppedSamples = t.get("Thread/DroppedSamples", droppedSamples);
        threadFaults = t.get("Thread/Faults", threadFaults);
        rejectedJumps = t.get("Thread/RejectedJumps", rejectedJumps);
        lastThreadFault = t.get("Thread/LastFault", lastThreadFault);
        threadCycles = t.get("Thread/Cycles", threadCycles);
        restoreYawOffset = t.get("Restore/YawOffset", restoreYawOffset);
        restoreYaw = t.get("Restore/Yaw", restoreYaw);
        restoreAgeSeconds = t.get("Restore/AgeSeconds", restoreAgeSeconds);
        threadAlive = t.get("Thread/Alive", threadAlive);
        staleRequestCycles = t.get("Thread/StaleRequestCycles", staleRequestCycles);
        nonFiniteDropped = t.get("Thread/NonFiniteDropped", nonFiniteDropped);
    }

    private static void copy(double[] from, double[] to) {
        System.arraycopy(from, 0, to, 0, Math.min(from.length, to.length));
    }

    private static void copy(boolean[] from, boolean[] to) {
        System.arraycopy(from, 0, to, 0, Math.min(from.length, to.length));
    }

    private static void copy(long[] from, long[] to) {
        System.arraycopy(from, 0, to, 0, Math.min(from.length, to.length));
    }

    private static void copy(String[] from, String[] to) {
        System.arraycopy(from, 0, to, 0, Math.min(from.length, to.length));
    }
}
