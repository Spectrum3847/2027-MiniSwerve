package frc.spectrumLib.swerve;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.ArrayList;
import java.util.List;

/**
 * Sticky faults on the steer motors and CANcoders, one bit mask per device (index i is bit i of
 * {@link #STEER_BITS} / {@link #ENCODER_BITS}). Sticky so a fault shorter than the 10 Hz read is
 * not missed. Cleared at boot, so a set bit means "happened since boot".
 */
final class SwerveStickyFaults {
    static final String[] STEER_BITS = {
        "RemoteSensorDataInvalid",
        "RemoteSensorReset",
        "FusedSensorOutOfSync",
        "BootDuringEnable",
        "Undervoltage",
        "UnstableSupplyV",
        "BridgeBrownout",
    };

    static final String[] ENCODER_BITS = {
        "BadMagnet", "BootDuringEnable", "Undervoltage", "Hardware",
    };

    private final TalonFX[] steer;
    private final CANcoder[] encoder;
    private final BaseStatusSignal[][] steerSignals;
    private final BaseStatusSignal[][] encoderSignals;

    SwerveStickyFaults(TalonFX[] steer, CANcoder[] encoder) {
        this.steer = steer;
        this.encoder = encoder;
        int n = steer.length;
        steerSignals = new BaseStatusSignal[n][];
        encoderSignals = new BaseStatusSignal[n][];
        for (int i = 0; i < n; i++) {
            TalonFX s = steer[i];
            steerSignals[i] =
                    new BaseStatusSignal[] {
                        s.getStickyFault_RemoteSensorDataInvalid(),
                        s.getStickyFault_RemoteSensorReset(),
                        s.getStickyFault_FusedSensorOutOfSync(),
                        s.getStickyFault_BootDuringEnable(),
                        s.getStickyFault_Undervoltage(),
                        s.getStickyFault_UnstableSupplyV(),
                        s.getStickyFault_BridgeBrownout(),
                    };
            CANcoder e = encoder[i];
            encoderSignals[i] =
                    new BaseStatusSignal[] {
                        e.getStickyFault_BadMagnet(),
                        e.getStickyFault_BootDuringEnable(),
                        e.getStickyFault_Undervoltage(),
                        e.getStickyFault_Hardware(),
                    };
        }
    }

    List<BaseStatusSignal> signals() {
        List<BaseStatusSignal> all = new ArrayList<>();
        for (int i = 0; i < steer.length; i++) {
            all.addAll(List.of(steerSignals[i]));
            all.addAll(List.of(encoderSignals[i]));
        }
        return all;
    }

    /** Blocking: boot only. Returns the first failure, or OK. */
    StatusCode clear() {
        StatusCode code = StatusCode.OK;
        for (int i = 0; i < steer.length; i++) {
            StatusCode s = steer[i].clearStickyFaults();
            StatusCode e = encoder[i].clearStickyFaults();
            code = !code.isOK() ? code : !s.isOK() ? s : e;
        }
        return code;
    }

    void read(long[] steerOut, long[] encoderOut) {
        for (int i = 0; i < steer.length; i++) {
            steerOut[i] = mask(steerSignals[i]);
            encoderOut[i] = mask(encoderSignals[i]);
        }
    }

    private static long mask(BaseStatusSignal[] bits) {
        long m = 0;
        for (int b = 0; b < bits.length; b++) {
            if (bits[b].getValueAsDouble() != 0) {
                m |= 1L << b;
            }
        }
        return m;
    }
}
