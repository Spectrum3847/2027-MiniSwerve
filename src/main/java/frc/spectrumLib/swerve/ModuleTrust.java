package frc.spectrumLib.swerve;

import org.littletonrobotics.junction.Logger;

/**
 * What each module can still do ({@link ModuleMode}) and which modules odometry can trust, from
 * logged inputs only (so replay agrees).
 *
 * <p>Driving never stops for a module fault: a bad drive motor makes its module {@link
 * ModuleMode#STEER_ONLY}; a bad steer motor, or an angle never known since boot, makes it {@link
 * ModuleMode#COAST}. A CANcoder lost after boot does not change the mode, because the steer motor
 * keeps the angle from its rotor. A steer motor that reboots loses that rotor angle, so the angle
 * is unknown until the CANcoder gives it back; if the CANcoder is gone too, the module coasts
 * instead of steering to a wrong angle and dragging the others.
 *
 * <p>Odometry is stricter: a module needs {@link ModuleMode#NORMAL}, a connected and readable
 * CANcoder, rotor and CANcoder in agreement (no FusedSensorOutOfSync), and fresh signals. A steer
 * motor that only reports RemoteSensorDataInvalid stays in: it steers from its rotor meanwhile, the
 * angle we read is still good, and the fault fires often while turning.
 */
public final class ModuleTrust {
    private final String prefix;
    private final int n;
    private final double[] weight;
    private final boolean[] trusted;
    private final boolean[] absoluteKnown;
    private final long[] seenSteerResets;
    private final ModuleMode[] mode;
    private final String[] modeNames;
    private int version;
    private final boolean[] cmdDrive;
    private final boolean[] cmdSteer;
    private final boolean[] cmdDriveSlow;
    private final boolean[] cmdSteerSlow;
    private ModuleCommands commands;

    public ModuleTrust(String prefix, int modules) {
        this.prefix = prefix;
        n = modules;
        weight = new double[n];
        trusted = new boolean[n];
        absoluteKnown = new boolean[n];
        seenSteerResets = new long[n];
        mode = new ModuleMode[n];
        modeNames = new String[n];
        java.util.Arrays.fill(mode, ModuleMode.NORMAL);
        commands = ModuleCommands.allNormal(n);
        cmdDrive = commands.drive().clone();
        cmdSteer = commands.steer().clone();
        cmdDriveSlow = new boolean[n];
        cmdSteerSlow = new boolean[n];
    }

    private static boolean set(boolean[] a, int i, boolean v) {
        boolean changed = a[i] != v;
        a[i] = v;
        return changed;
    }

    /** A new object only when it changes. */
    public ModuleCommands commands() {
        return commands;
    }

    /** Once per main loop, after inputs. */
    public void update(SwerveHealth h) {
        boolean changed = false;
        for (int i = 0; i < n; i++) {
            boolean encoder = h.encoderConnected[i] && h.encoderConfigured[i] && h.magnetOk[i];
            if (h.steerResets[i] != seenSteerResets[i]) {
                // Rebooted: its rotor angle is gone.
                seenSteerResets[i] = h.steerResets[i];
                absoluteKnown[i] = false;
            }
            if (encoder && h.steerConnected[i] && h.steerConfigured[i] && h.fusedOk[i]) {
                absoluteKnown[i] = true;
            }
            boolean steerUsable = h.steerConnected[i] && h.steerConfigured[i] && absoluteKnown[i];
            // Out of sync does not stop the module: Phoenix re-syncs to the CANcoder, which is on
            // the module shaft. Only odometry distrusts it until it clears.
            boolean driveUsable = h.driveConnected[i] && h.driveConfigured[i];
            ModuleMode m =
                    !steerUsable
                            ? ModuleMode.COAST
                            : driveUsable ? ModuleMode.NORMAL : ModuleMode.STEER_ONLY;
            if (m != mode[i]) {
                mode[i] = m;
                changed = true;
            }
            // Coast only what could do harm; a configured motor keeps its command even unheard.
            boolean steerCmd = h.steerConfigured[i] && absoluteKnown[i];
            boolean driveCmd = h.driveConfigured[i] && steerUsable;
            changed |= set(cmdSteer, i, steerCmd);
            changed |= set(cmdDrive, i, driveCmd);
            changed |= set(cmdSteerSlow, i, !h.steerConnected[i]);
            changed |= set(cmdDriveSlow, i, !h.driveConnected[i]);
            modeNames[i] = m.name();
            trusted[i] = m == ModuleMode.NORMAL && encoder && !h.fusedOutOfSync[i];
        }
        if (changed) {
            version++;
            commands =
                    new ModuleCommands(
                            cmdDrive.clone(),
                            cmdSteer.clone(),
                            cmdDriveSlow.clone(),
                            cmdSteerSlow.clone());
        }
        Logger.recordOutput(prefix + "/Mode", modeNames);
        // Health only; each sample also needs fresh signals
        Logger.recordOutput(prefix + "/Trusted", trusted);
        Logger.recordOutput(prefix + "/AbsoluteAngleKnown", absoluteKnown);
    }

    /** 1 if trusted and fresh, else 0. Reused array. */
    public double[] weights(SwerveSample s) {
        for (int i = 0; i < n; i++) {
            weight[i] = trusted[i] && s.moduleOk[i] ? 1.0 : 0.0;
        }
        return weight;
    }

    public ModuleMode[] modes() {
        return mode.clone();
    }

    /** Increments whenever any module's mode or commands change. */
    public int version() {
        return version;
    }

    /** Modules not in {@link ModuleMode#NORMAL}, for alerts; empty when all are. */
    public String degradedSummary(String[] names) {
        // Cached: called every loop.
        if (summaryVersion == version && summary != null) {
            return summary;
        }
        summaryVersion = version;
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < n; i++) {
            if (mode[i] != ModuleMode.NORMAL) {
                if (sb.length() > 0) {
                    sb.append(", ");
                }
                sb.append(names[i]).append(' ').append(mode[i]);
            }
        }
        summary = sb.toString();
        return summary;
    }

    private int summaryVersion;
    private String summary;
}
