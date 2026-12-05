package frc.spectrumLib.swerve;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;

/**
 * Each device's firmware version ("major.minor.bugfix.build"), read once at boot. Mismatched steer
 * motor and CANcoder firmware can mistrust the fused sensor, so the versions are logged.
 *
 * <p>Blocking: boot only, before {@code optimizeBusUtilization} turns the version frames off.
 */
final class SwerveFirmware {
    private SwerveFirmware() {}

    // A missing device costs this once at boot.
    private static final double TIMEOUT_S = 0.25;

    static String of(TalonFX d) {
        return of(
                d.getVersionMajor(),
                d.getVersionMinor(),
                d.getVersionBugfix(),
                d.getVersionBuild());
    }

    static String of(CANcoder d) {
        return of(
                d.getVersionMajor(),
                d.getVersionMinor(),
                d.getVersionBugfix(),
                d.getVersionBuild());
    }

    static String of(Pigeon2 d) {
        return of(
                d.getVersionMajor(),
                d.getVersionMinor(),
                d.getVersionBugfix(),
                d.getVersionBuild());
    }

    private static String of(
            StatusSignal<Integer> major,
            StatusSignal<Integer> minor,
            StatusSignal<Integer> bugfix,
            StatusSignal<Integer> build) {
        StatusCode code = BaseStatusSignal.waitForAll(TIMEOUT_S, major, minor, bugfix, build);
        if (!code.isOK()) {
            return "unknown (" + code.getName() + ")";
        }
        return major.getValue()
                + "."
                + minor.getValue()
                + "."
                + bugfix.getValue()
                + "."
                + build.getValue();
    }
}
