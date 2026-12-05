package frc.spectrumLib.swerve;

import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.MotionMagicExpoTorqueCurrentFOC;
import com.ctre.phoenix6.controls.MotionMagicExpoVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import frc.spectrumLib.hardware.SimFaults;

/**
 * Module targets to Phoenix control requests, shared by {@link SwerveIOPhoenix} and SpectrumSim's
 * {@code SwerveIOSim}, so the sim runs on exactly the requests the robot sends. Reuses one request
 * object per kind: no allocation per cycle.
 */
public final class SwerveRequests {
    public interface Motors {
        void setDrive(int i, ControlRequest r);

        void setSteer(int i, ControlRequest r);
    }

    // UpdateFreqHz 0: send each setpoint once, not also on Phoenix's 100 Hz repeat timer.
    private final VelocityTorqueCurrentFOC driveRequest =
            new VelocityTorqueCurrentFOC(0).withUpdateFreqHz(0);
    private final PositionTorqueCurrentFOC steerRequest =
            new PositionTorqueCurrentFOC(0).withUpdateFreqHz(0);
    private final MotionMagicExpoTorqueCurrentFOC steerExpoRequest =
            new MotionMagicExpoTorqueCurrentFOC(0).withUpdateFreqHz(0);
    private final PositionVoltage steerVoltageRequest =
            new PositionVoltage(0).withEnableFOC(true).withUpdateFreqHz(0);
    private final MotionMagicExpoVoltage steerExpoVoltageRequest =
            new MotionMagicExpoVoltage(0).withEnableFOC(true).withUpdateFreqHz(0);
    private final NeutralOut neutral = new NeutralOut().withUpdateFreqHz(0);
    // Same, or Phoenix resends it at 100 Hz to a dead motor.
    private final CoastOut coast = new CoastOut().withUpdateFreqHz(0);

    private final PhoenixSwerveConfig cfg;
    private final SimFaults faults;
    private final String[] driveName;
    private final String[] steerName;
    private final double metersPerWheelRotation;

    // Cycles between commands to a disconnected motor (10 Hz).
    private final int slowDivisor;

    private long cycle;

    /**
     * @param faults simulated faults; null on the robot
     */
    public SwerveRequests(PhoenixSwerveConfig cfg, SimFaults faults) {
        this.cfg = cfg;
        this.faults = faults;
        int n = cfg.modules();
        driveName = new String[n];
        steerName = new String[n];
        for (int i = 0; i < n; i++) {
            driveName[i] = "Drive" + i;
            steerName[i] = "Steer" + i;
        }
        metersPerWheelRotation = 2 * Math.PI * cfg.wheelRadius();
        slowDivisor = Math.max(1, (int) Math.round(cfg.signalHz() / 10.0));
    }

    /** CANivore only. */
    public void setTimesync(boolean timesync) {
        driveRequest.UseTimesync = timesync;
        steerRequest.UseTimesync = timesync;
        steerExpoRequest.UseTimesync = timesync;
        steerVoltageRequest.UseTimesync = timesync;
        steerExpoVoltageRequest.UseTimesync = timesync;
    }

    /**
     * @param measuredSteerRps each module's measured turn rate (rps), for the coupling feedforward
     */
    public void setModules(
            double[] angle,
            double[] velocity,
            double[] steerVelocityPlan,
            double[] wheelForce,
            ModuleCommands commands,
            double[] measuredSteerRps,
            Motors m) {
        double couple = cfg.coupleRatio() / cfg.driveRatio();
        // Wheel force (N) to torque current (A): F * r / (ratio * Kt).
        double ampsPerNewton = cfg.wheelRadius() / (cfg.driveRatio() * cfg.driveKt());
        // A disconnected motor may still listen: command it every slowDivisor cycles only.
        boolean slowTurn = cycle++ % slowDivisor == 0;
        for (int i = 0; i < angle.length; i++) {
            if ((!commands.steerSlow()[i] || slowTurn) && !unpowered(steerName[i])) {
                if (commands.steer()[i]) {
                    double target = angle[i] / (2 * Math.PI);
                    double steerRps = steerVelocityPlan[i] / (2 * Math.PI);
                    // Planned turn rate keeps the steer D term from fighting the motion.
                    if (cfg.steerVoltage()) {
                        m.setSteer(
                                i,
                                cfg.steerMotionMagicExpo()
                                        ? steerExpoVoltageRequest.withPosition(target)
                                        : steerVoltageRequest
                                                .withPosition(target)
                                                .withVelocity(steerRps));
                    } else {
                        m.setSteer(
                                i,
                                cfg.steerMotionMagicExpo()
                                        ? steerExpoRequest.withPosition(target)
                                        : steerRequest.withPosition(target).withVelocity(steerRps));
                    }
                } else {
                    m.setSteer(i, coast);
                }
            }
            if ((!commands.driveSlow()[i] || slowTurn) && !unpowered(driveName[i])) {
                if (commands.drive()[i]) {
                    double wheelRps = velocity[i] / metersPerWheelRotation;
                    // Measured, not commanded, turn rate: a commanded one spikes on angle jumps.
                    m.setDrive(
                            i,
                            driveRequest
                                    .withVelocity(wheelRps + measuredSteerRps[i] * couple)
                                    .withFeedForward(wheelForce[i] * ampsPerNewton));
                } else {
                    m.setDrive(i, coast);
                }
            }
        }
    }

    public void setNeutral(Motors m) {
        for (int i = 0; i < cfg.modules(); i++) {
            m.setDrive(i, neutral);
            m.setSteer(i, neutral);
        }
    }

    private boolean unpowered(String device) {
        return faults != null && faults.unpowered(device);
    }
}
