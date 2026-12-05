package frc.spectrumLib.swerve;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.spectrumLib.hardware.PhoenixBackground;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicIntegerArray;

/**
 * Brake or coast on one set of motors (the drives, or the steers), applied on {@link
 * PhoenixBackground}.
 *
 * <p>A newer request skips older queued applies, so brake at enable never waits behind a retrying
 * coast. Each switch re-applies the boot MotorOutput group with only NeutralMode changed, so the
 * inversion is never rebuilt here.
 */
final class MotorNeutralMode {
    private final TalonFX[] motors;
    private final String name;
    private final MotorOutputConfigs[] bootOutput;
    private final AtomicIntegerArray applied; // 1 brake, 0 coast
    private final AtomicInteger generation = new AtomicInteger();
    private volatile boolean wanted = true;

    /**
     * @param motors filled in by the caller before the first apply
     * @param name background call name for logs; "/i" is appended
     */
    MotorNeutralMode(TalonFX[] motors, String name) {
        this.motors = motors;
        this.name = name;
        bootOutput = new MotorOutputConfigs[motors.length];
        applied = new AtomicIntegerArray(motors.length);
    }

    boolean wantedBrake() {
        return wanted;
    }

    /** Blocking: boot or the background thread. Records the MotorOutput group applied. */
    StatusCode applyFull(int i, TalonFXConfiguration config, boolean brake) {
        bootOutput[i] = config.MotorOutput;
        StatusCode code = motors[i].getConfigurator().apply(config);
        if (code.isOK()) {
            applied.set(i, brake ? 1 : 0);
        }
        return code;
    }

    /** Main thread, non-blocking. */
    void request(boolean brake) {
        wanted = brake;
        int gen = generation.incrementAndGet();
        for (int i = 0; i < motors.length; i++) {
            final int m = i;
            PhoenixBackground.run(
                    name + "/" + i,
                    () -> {
                        if (generation.get() != gen || bootOutput[m] == null) {
                            return StatusCode.OK; // superseded, or never configured yet
                        }
                        var out = bootOutput[m].clone();
                        out.NeutralMode = brake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
                        StatusCode code = motors[m].getConfigurator().apply(out);
                        if (code.isOK()) {
                            applied.set(m, brake ? 1 : 0);
                        }
                        return code;
                    },
                    null);
        }
    }

    boolean allBrake() {
        for (int i = 0; i < motors.length; i++) {
            if (applied.get(i) != 1) {
                return false;
            }
        }
        return true;
    }
}
