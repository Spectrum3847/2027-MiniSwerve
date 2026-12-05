package frc.spectrumLib.swerve;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import frc.spectrumLib.hardware.PhoenixDeviceSet;
import frc.spectrumLib.hardware.SimFaults;
import java.util.ArrayList;
import java.util.List;
import java.util.function.LongConsumer;
import org.wpilib.system.RobotController;

/**
 * Our swerve on plain Phoenix 6 Pro devices (no CTRE swerve API). Module control runs on the motors
 * at 1 kHz; the 250 Hz thread only sends setpoints and reads latency-compensated signals.
 *
 * <p>The desktop sim normally uses SpectrumSim's {@code SwerveIOSim}. This IO also runs in sim on
 * Phoenix's own simulator, to check SpectrumSim's models against CTRE's: SpectrumSim reaches the
 * devices through {@link #simDevices} and paces the reads with {@link #setSimPacer}.
 *
 * <p>Configs are in {@link SwervePhoenixConfigs}; reboot detection and config retries in {@code
 * PhoenixDeviceSet}; sticky faults in {@link SwerveStickyFaults}; firmware in {@link
 * SwerveFirmware}.
 *
 * <p>Over 400 lines: the one place that holds every swerve device and signal.
 *
 * <p>Index: constructor | {@link #waitForSample} | {@link #setModules} | {@link
 * #retryFailedConfigs} | {@link #setBrake} | {@link #updateHealth}
 */
public final class SwerveIOPhoenix implements SwerveIO {
    private final PhoenixSwerveConfig cfg;
    private final int n;
    private final TalonFX[] drive;
    private final TalonFX[] steer;
    private final CANcoder[] encoder;
    private final Pigeon2 pigeon;

    private final StatusSignal<?>[] drivePosition;
    private final StatusSignal<?>[] driveVelocity;
    private final StatusSignal<?>[] steerPosition;
    private final StatusSignal<?>[] steerVelocity;
    private final StatusSignal<?> yaw;
    private final StatusSignal<?> yawRate;
    private final BaseStatusSignal[] fast;
    private final BaseStatusSignal[] slow;
    private final PacedSignals paced;

    private final double metersPerWheelRotation;

    // Desktop sim only: waits out the rest of a period, given the read's start (ns).
    private volatile LongConsumer simPacer;

    private final SwerveRequests requests;
    private final double[] measuredSteerRps;

    // Logged only, never waited on: per module drive torque current, drive voltage and steer
    // torque current, then the Pigeon's accelerometer x, y, z.
    private final BaseStatusSignal[] diagnostic;

    private static final int DIAGNOSTIC_PER_MODULE = 3;
    private static final double GRAVITY = 9.80665;
    private final SwerveRequests.Motors motors =
            new SwerveRequests.Motors() {
                @Override
                public void setDrive(int i, ControlRequest r) {
                    drive[i].setControl(r);
                }

                @Override
                public void setSteer(int i, ControlRequest r) {
                    steer[i].setControl(r);
                }
            };

    private final Pigeon2Configuration pigeonConfig;

    private final boolean timesync;
    private final MotorNeutralMode driveNeutral;
    private final MotorNeutralMode steerNeutral;
    private final SwerveStickyFaults sticky;
    private String stickyClear = "not run";
    private final String[] driveFirmware;
    private final String[] steerFirmware;
    private final String[] encoderFirmware;
    private final String pigeonFirmware;

    private final SimFaults faults;

    // Device names as in PhoenixDeviceSet, built once: no strings per cycle.
    private final String[] driveName;

    private final String[] steerName;

    private final PhoenixDeviceSet devices = new PhoenixDeviceSet("Swerve");

    private final int[] driveIndex;
    private final int[] steerIndex;
    private final int[] encoderIndex;
    private final int pigeonIndex;

    /**
     * Blocking (config applies): robot init only.
     *
     * @param faults simulated device faults (sim only; null on the robot)
     */
    public SwerveIOPhoenix(PhoenixSwerveConfig cfg, SimFaults faults) {
        this.cfg = cfg;
        this.faults = faults;
        devices.setSimFaults(faults);
        n = cfg.modules();
        CANBus bus = new CANBus(cfg.canBus());
        // CANivore with Pro only; SystemCore's own bus does not support timesync.
        timesync = bus.isNetworkFD() && cfg.allowTimesync();
        requests = new SwerveRequests(cfg, faults);
        requests.setTimesync(timesync);
        measuredSteerRps = new double[n];
        drive = new TalonFX[n];
        driveNeutral = new MotorNeutralMode(drive, "Swerve/DriveBrake");
        steer = new TalonFX[n];
        steerNeutral = new MotorNeutralMode(steer, "Swerve/SteerBrake");
        encoder = new CANcoder[n];
        drivePosition = new StatusSignal<?>[n];
        driveVelocity = new StatusSignal<?>[n];
        steerPosition = new StatusSignal<?>[n];
        steerVelocity = new StatusSignal<?>[n];
        metersPerWheelRotation = 2 * Math.PI * cfg.wheelRadius();
        pigeon = new Pigeon2(cfg.pigeonId(), bus);
        driveIndex = new int[n];
        driveName = new String[n];
        steerName = new String[n];
        for (int i = 0; i < n; i++) {
            driveName[i] = "Drive" + i;
            steerName[i] = "Steer" + i;
        }
        steerIndex = new int[n];
        encoderIndex = new int[n];
        pigeonConfig = new Pigeon2Configuration();
        pigeonConfig.MountPose.MountPoseYaw = cfg.pigeonMountPose()[0];
        pigeonConfig.MountPose.MountPosePitch = cfg.pigeonMountPose()[1];
        pigeonConfig.MountPose.MountPoseRoll = cfg.pigeonMountPose()[2];
        pigeonIndex =
                devices.add("Pigeon", pigeon, () -> pigeon.getConfigurator().apply(pigeonConfig));

        List<BaseStatusSignal> fastList = new ArrayList<>();
        List<BaseStatusSignal> slowList = new ArrayList<>();
        for (int i = 0; i < n; i++) {
            encoder[i] = new CANcoder(cfg.encoderIds()[i], bus);
            drive[i] = new TalonFX(cfg.driveIds()[i], bus);
            steer[i] = new TalonFX(cfg.steerIds()[i], bus);
            final int m = i;
            // Each device separately: one failure only degrades its own part, and is retried.
            encoderIndex[i] =
                    devices.add(
                            "Encoder" + i,
                            encoder[i],
                            () ->
                                    encoder[m]
                                            .getConfigurator()
                                            .apply(SwervePhoenixConfigs.encoder(cfg, m)));
            steerIndex[i] = devices.add(steerName[i], steer[i], () -> applySteerConfig(m));
            driveIndex[i] = devices.add(driveName[i], drive[i], () -> applyDriveConfig(m));

            drivePosition[i] = drive[i].getPosition();
            driveVelocity[i] = drive[i].getVelocity();
            steerPosition[i] = steer[i].getPosition();
            steerVelocity[i] = steer[i].getVelocity();
            fastList.addAll(
                    List.of(
                            drivePosition[i],
                            driveVelocity[i],
                            steerPosition[i],
                            steerVelocity[i]));
            slowList.addAll(
                    List.of(
                            drive[i].getStatorCurrent(),
                            steer[i].getStatorCurrent(),
                            drive[i].getSupplyCurrent(),
                            steer[i].getSupplyCurrent(),
                            drive[i].getDeviceTemp(),
                            steer[i].getDeviceTemp(),
                            drive[i].getSupplyVoltage(),
                            steer[i].getFault_FusedSensorOutOfSync(),
                            steer[i].getFault_RemoteSensorDataInvalid(),
                            encoder[i].getFault_BadMagnet(),
                            steer[i].getSupplyVoltage(),
                            encoder[i].getMagnetHealth()));
        }
        // Tilt from the quaternion, as Pigeon2.getRotation3d reads it: WPILib's frame, no Euler
        // sign conventions.
        slowList.addAll(
                List.of(
                        pigeon.getQuatW(),
                        pigeon.getQuatX(),
                        pigeon.getQuatY(),
                        pigeon.getQuatZ()));
        sticky = new SwerveStickyFaults(steer, encoder);
        slowList.addAll(sticky.signals());
        yaw = pigeon.getYaw();
        yawRate = pigeon.getAngularVelocityZWorld();
        fastList.add(yaw);
        fastList.add(yawRate);
        fast = fastList.toArray(new BaseStatusSignal[0]);
        // One group per device (drive, steer per module, then the Pigeon).
        int[][] groups = new int[2 * n + 1][];
        for (int i = 0; i < n; i++) {
            groups[2 * i] = new int[] {4 * i, 4 * i + 1};
            groups[2 * i + 1] = new int[] {4 * i + 2, 4 * i + 3};
        }
        groups[2 * n] = new int[] {4 * n, 4 * n + 1};
        paced = new PacedSignals(fast, groups);
        slow = slowList.toArray(new BaseStatusSignal[0]);
        diagnostic = new BaseStatusSignal[DIAGNOSTIC_PER_MODULE * n + 3];
        for (int i = 0; i < n; i++) {
            diagnostic[DIAGNOSTIC_PER_MODULE * i] = drive[i].getTorqueCurrent();
            diagnostic[DIAGNOSTIC_PER_MODULE * i + 1] = drive[i].getMotorVoltage();
            diagnostic[DIAGNOSTIC_PER_MODULE * i + 2] = steer[i].getTorqueCurrent();
        }
        diagnostic[DIAGNOSTIC_PER_MODULE * n] = pigeon.getAccelerationX();
        diagnostic[DIAGNOSTIC_PER_MODULE * n + 1] = pigeon.getAccelerationY();
        diagnostic[DIAGNOSTIC_PER_MODULE * n + 2] = pigeon.getAccelerationZ();
        // Before the signal setup turns the version frames off.
        driveFirmware = new String[n];
        steerFirmware = new String[n];
        encoderFirmware = new String[n];
        for (int i = 0; i < n; i++) {
            driveFirmware[i] = SwerveFirmware.of(drive[i]);
            steerFirmware[i] = SwerveFirmware.of(steer[i]);
            encoderFirmware[i] = SwerveFirmware.of(encoder[i]);
        }
        pigeonFirmware = SwerveFirmware.of(pigeon);
        devices.setSignals(
                () ->
                        SwervePhoenixConfigs.signals(
                                cfg.signalHz(),
                                cfg.encoderSignalHz(),
                                cfg.diagnosticSignalHz(),
                                fast,
                                slow,
                                diagnostic,
                                drive,
                                steer,
                                encoder,
                                pigeon));
        devices.configureAtBoot();
        // Old faults would hide what happens now.
        stickyClear = sticky.clear().getName();
    }

    /** For a desktop sim to move; never used on the robot. */
    public record SimDevices(
            TalonFX[] drive, TalonFX[] steer, CANcoder[] encoder, Pigeon2 pigeon) {}

    public SimDevices simDevices() {
        return new SimDevices(drive, steer, encoder, pigeon);
    }

    /** Desktop sim: read without waiting, then {@code pacer} waits out the period. Null: robot. */
    public void setSimPacer(LongConsumer pacer) {
        simPacer = pacer;
    }

    // Slow signals per module, in the order added to slowList.
    private static final int SLOW_PER_MODULE = 12;

    private com.ctre.phoenix6.StatusCode applyDriveConfig(int i) {
        boolean brake = driveNeutral.wantedBrake();
        return driveNeutral.applyFull(i, SwervePhoenixConfigs.drive(cfg, i, brake), brake);
    }

    private com.ctre.phoenix6.StatusCode applySteerConfig(int i) {
        boolean brake = steerNeutral.wantedBrake();
        return steerNeutral.applyFull(i, SwervePhoenixConfigs.steer(cfg, i, brake), brake);
    }

    @Override
    public void waitForSample(SwerveSample out) {
        boolean good;
        LongConsumer pacer = simPacer;
        if (pacer != null) {
            // Desktop: physics runs on its own thread; read what the simulator reports.
            long start = System.nanoTime();
            good = BaseStatusSignal.refreshAll(fast).isOK();
            pacer.accept(start);
        } else {
            good = paced.waitForSample(2.0 / cfg.signalHz());
        }
        out.allGood = good;
        // Capture time: mean of the fresh signals' own timestamps (receive time, or CANivore time
        // with timesync), on Phoenix's clock.
        double sum = 0;
        int count = 0;
        for (BaseStatusSignal sig : fast) {
            if (sig.getStatus().isOK()) {
                var all = sig.getAllTimestamps();
                sum += (timesync ? all.getCANivoreTimestamp() : all.getSystemTimestamp()).getTime();
                count++;
            }
        }
        double phoenixNow = Utils.getCurrentTimeSeconds();
        double phoenixTime = count > 0 ? sum / count : phoenixNow;
        // Shift to the robot's clock (the camera frames' clock) by the offset read back to back.
        out.timestamp = phoenixTime + (RobotController.getMonotonicTime() * 1e-9 - phoenixNow);
        out.gyroOk = yaw.getStatus().isOK() && yawRate.getStatus().isOK();
        double couple = cfg.coupleRatio() / cfg.driveRatio();
        for (int i = 0; i < n; i++) {
            if (faults != null && (unheard(driveName[i]) || unheard(steerName[i]))) {
                // Sim: no frames, so readings freeze as on the robot.
                out.moduleOk[i] = false;
                continue;
            }
            double steerRot =
                    BaseStatusSignal.getLatencyCompensatedValueAsDouble(
                            steerPosition[i], steerVelocity[i]);
            double wheelRot =
                    BaseStatusSignal.getLatencyCompensatedValueAsDouble(
                            drivePosition[i], driveVelocity[i]);
            // MK4i: turning the module turns the drive gearing; remove that from wheel travel.
            out.distance[i] = (wheelRot - steerRot * couple) * metersPerWheelRotation;
            out.velocity[i] =
                    (driveVelocity[i].getValueAsDouble()
                                    - steerVelocity[i].getValueAsDouble() * couple)
                            * metersPerWheelRotation;
            out.angle[i] = SwerveMath.angleModulus(steerRot * 2 * Math.PI);
            out.moduleOk[i] =
                    drivePosition[i].getStatus().isOK()
                            && driveVelocity[i].getStatus().isOK()
                            && steerPosition[i].getStatus().isOK()
                            && steerVelocity[i].getStatus().isOK();
        }
        out.yaw = Math.toRadians(BaseStatusSignal.getLatencyCompensatedValueAsDouble(yaw, yawRate));
        out.angularVelocityZWorld = Math.toRadians(yawRate.getValueAsDouble());
        if (cfg.diagnosticSignalHz() > 0) {
            // Log only: take what has arrived, no waiting.
            BaseStatusSignal.refreshAll(diagnostic);
            for (int i = 0; i < n; i++) {
                int b = DIAGNOSTIC_PER_MODULE * i;
                out.driveCurrent[i] = diagnostic[b].getValueAsDouble();
                out.driveVoltage[i] = diagnostic[b + 1].getValueAsDouble();
                out.steerCurrent[i] = diagnostic[b + 2].getValueAsDouble();
            }
            int a = DIAGNOSTIC_PER_MODULE * n;
            out.accelerationX = diagnostic[a].getValueAsDouble() * GRAVITY;
            out.accelerationY = diagnostic[a + 1].getValueAsDouble() * GRAVITY;
            out.accelerationZ = diagnostic[a + 2].getValueAsDouble() * GRAVITY;
        }
    }

    private boolean unheard(String device) {
        return faults != null && faults.unheard(device);
    }

    @Override
    public void setModules(
            double[] angle,
            double[] velocity,
            double[] steerVelocityPlan,
            double[] wheelForce,
            ModuleCommands commands) {
        for (int i = 0; i < n; i++) {
            measuredSteerRps[i] = steerVelocity[i].getValueAsDouble();
        }
        requests.setModules(
                angle, velocity, steerVelocityPlan, wheelForce, commands, measuredSteerRps, motors);
    }

    @Override
    public void retryFailedConfigs() {
        devices.poll();
    }

    @Override
    public void setBrake(boolean brake) {
        driveNeutral.request(brake);
        steerNeutral.request(brake);
    }

    @Override
    public void setNeutral() {
        requests.setNeutral(motors);
    }

    @Override
    public void updateHealth(SwerveHealth h) {
        BaseStatusSignal.refreshAll(slow);
        for (int i = 0; i < n; i++) {
            int b = i * SLOW_PER_MODULE;
            h.driveConnected[i] = devices.connected(driveIndex[i]);
            h.steerConnected[i] = devices.connected(steerIndex[i]);
            h.encoderConnected[i] = devices.connected(encoderIndex[i]);
            h.driveConfigured[i] = devices.configured(driveIndex[i]);
            h.steerConfigured[i] = devices.configured(steerIndex[i]);
            h.encoderConfigured[i] = devices.configured(encoderIndex[i]);
            h.steerResets[i] = devices.resets(steerIndex[i]);
            h.driveStatorCurrent[i] = slow[b].getValueAsDouble();
            h.steerStatorCurrent[i] = slow[b + 1].getValueAsDouble();
            h.driveSupplyCurrent[i] = slow[b + 2].getValueAsDouble();
            h.steerSupplyCurrent[i] = slow[b + 3].getValueAsDouble();
            h.driveDeviceTemp[i] = slow[b + 4].getValueAsDouble();
            h.steerDeviceTemp[i] = slow[b + 5].getValueAsDouble();
            // Fault signals: 1 when active.
            h.fusedOutOfSync[i] = slow[b + 7].getValueAsDouble() != 0;
            h.remoteSensorInvalid[i] = slow[b + 8].getValueAsDouble() != 0;
            h.fusedOk[i] = !h.fusedOutOfSync[i] && !h.remoteSensorInvalid[i];
            h.magnetOk[i] = slow[b + 9].getValueAsDouble() == 0;
            h.driveSupplyVoltage[i] = slow[b + 6].getValueAsDouble();
            h.steerSupplyVoltage[i] = slow[b + 10].getValueAsDouble();
            var health =
                    com.ctre.phoenix6.signals.MagnetHealthValue.valueOf(
                            (int) slow[b + 11].getValueAsDouble());
            h.magnetHealth[i] = health != null ? health.name() : "Magnet_Invalid";
        }
        // Highest among connected drive motors: one unplugged motor must not freeze it.
        double volts = Double.NaN;
        for (int i = 0; i < n; i++) {
            if (h.driveConnected[i]) {
                double v = h.driveSupplyVoltage[i];
                volts = Double.isNaN(volts) ? v : Math.max(volts, v);
            }
        }
        h.supplyVoltage = Double.isNaN(volts) ? 0.0 : volts;
        h.pigeonConnected = devices.connected(pigeonIndex) && devices.configured(pigeonIndex);
        int q = n * SLOW_PER_MODULE;
        // All four quaternion signals must be OK, or the tilt is wrong.
        h.tiltOk =
                h.pigeonConnected
                        && slow[q].getStatus().isOK()
                        && slow[q + 1].getStatus().isOK()
                        && slow[q + 2].getStatus().isOK()
                        && slow[q + 3].getStatus().isOK();
        if (h.tiltOk) {
            var tilt =
                    new org.wpilib.math.geometry.Rotation3d(
                            new org.wpilib.math.geometry.Quaternion(
                                    slow[q].getValueAsDouble(),
                                    slow[q + 1].getValueAsDouble(),
                                    slow[q + 2].getValueAsDouble(),
                                    slow[q + 3].getValueAsDouble()));
            h.roll = tilt.getX();
            h.pitch = tilt.getY();
        } else {
            h.roll = 0;
            h.pitch = 0;
        }
        h.timesync = timesync;
        h.deviceResets = devices.resets();
        h.signalsSet = devices.signalsSet();
        h.driveBrake = driveNeutral.allBrake();
        h.steerBrake = steerNeutral.allBrake();
        sticky.read(h.steerSticky, h.encoderSticky);
        h.stickyClear = stickyClear;
        System.arraycopy(driveFirmware, 0, h.driveFirmware, 0, n);
        System.arraycopy(steerFirmware, 0, h.steerFirmware, 0, n);
        System.arraycopy(encoderFirmware, 0, h.encoderFirmware, 0, n);
        h.pigeonFirmware = pigeonFirmware;
    }
}
