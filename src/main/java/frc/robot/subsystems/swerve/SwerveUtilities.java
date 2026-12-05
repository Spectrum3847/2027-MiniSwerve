package frc.robot.subsystems.swerve;

import frc.spectrumLib.hardware.FirmwareCheck;
import frc.spectrumLib.swerve.CoastOnDisable;
import frc.spectrumLib.swerve.SwerveIO;
import frc.spectrumLib.swerve.SwerveInputs;
import frc.spectrumLib.swerve.WheelRadiusCharacterizer;
import org.littletonrobotics.junction.Logger;

/** Drivetrain housekeeping beside driving: brake/coast on disable, wheel radius, firmware check. */
final class SwerveUtilities {
    private final SwerveIO io;
    private final boolean coastOnDisable = SwerveSettings.COAST_ON_DISABLE.get();
    private final CoastOnDisable coast =
            new CoastOnDisable(0.05, SwerveSettings.COAST_DELAY_SECONDS.get());
    private final WheelRadiusCharacterizer radius;

    /** Boot configures brake, so nothing is sent until the first change. */
    private boolean brakeRequested = true;

    private double characterizingFor;
    private double sinceBrakeRequest;
    private boolean radiusStarted;

    private static final String[] MODULE = {"FL", "FR", "BL", "BR"};
    private String[] firmwareProblems = new String[0];
    private final frc.spectrumLib.telemetry.Alert firmwareAlert =
            new frc.spectrumLib.telemetry.Alert(
                    "Swerve firmware", frc.spectrumLib.telemetry.Alert.Level.MEDIUM);

    /** Once, on the first health reading with firmware versions: flags mismatched devices. */
    private void checkFirmware(SwerveInputs inputs) {
        var h = inputs.health;
        if (firmwareProblems.length == 0 && !"unknown".equals(h.driveFirmware[0])) {
            int n = h.driveFirmware.length;
            String[] talonNames = new String[2 * n];
            String[] talons = new String[2 * n];
            String[] encoderNames = new String[n];
            for (int i = 0; i < n; i++) {
                talonNames[i] = MODULE[i] + " drive";
                talonNames[n + i] = MODULE[i] + " steer";
                talons[i] = h.driveFirmware[i];
                talons[n + i] = h.steerFirmware[i];
                encoderNames[i] = MODULE[i] + " CANcoder";
            }
            var all = new java.util.ArrayList<String>();
            all.addAll(FirmwareCheck.problems(talonNames, talons));
            all.addAll(FirmwareCheck.problems(encoderNames, h.encoderFirmware));
            all.addAll(
                    FirmwareCheck.problems(
                            new String[] {"Pigeon"}, new String[] {h.pigeonFirmware}));
            // An empty result still marks the check as done.
            firmwareProblems = all.isEmpty() ? new String[] {"none"} : all.toArray(new String[0]);
            if (!all.isEmpty()) {
                firmwareAlert.setText("Swerve firmware: " + String.join("; ", all));
                firmwareAlert.set(true);
            }
        }
        // One line per problem; "none" when all match, empty until read.
        Logger.recordOutput("Swerve/Firmware/Problems", firmwareProblems);
    }

    /** Spin time before the wheel-radius measurement starts (s). */
    private static final double SETTLE_SECONDS = 1.0;

    SwerveUtilities(SwerveIO io, double[] mx, double[] my) {
        this.io = io;
        radius = new WheelRadiusCharacterizer(mx, my);
    }

    /** Once per main loop, after inputs. */
    void update(SwerveInputs inputs, boolean enabled, boolean characterizing, double dt) {
        double fastest = 0;
        if (inputs.count > 0) {
            for (double v : inputs.samples[inputs.count - 1].velocity) {
                fastest = Math.max(fastest, Math.abs(v));
            }
        }
        boolean brake = !coastOnDisable || coast.brake(enabled, fastest, dt);
        sinceBrakeRequest += dt;
        // Request on a change, and again (about once a second) while the applied state does not
        // match: an apply can fail, and a rebooted drive motor comes back in its boot mode.
        boolean mismatch = inputs.health.driveBrake != brake || inputs.health.steerBrake != brake;
        if (brake != brakeRequested || (mismatch && sinceBrakeRequest >= 1.0)) {
            // A config apply: SwerveIO does it on its own thread.
            io.setBrake(brake);
            brakeRequested = brake;
            sinceBrakeRequest = 0;
        }
        // Wanted; Health/DriveBrake and Health/SteerBrake are what was applied.
        Logger.recordOutput("Swerve/DriveBrakeWanted", brake);
        checkFirmware(inputs);

        if (characterizing) {
            characterizingFor += dt;
            // Wait for a steady spin: wheel turn-in and ramp-up would bias the ratio.
            double yawRate =
                    inputs.count > 0 ? inputs.samples[inputs.count - 1].angularVelocityZWorld : 0;
            boolean steady =
                    Math.abs(yawRate) >= 0.9 * Math.abs(SwerveSettings.WHEEL_RADIUS_SPIN.get());
            if (characterizingFor >= SETTLE_SECONDS && (steady || radiusStarted)) {
                radiusStarted = true;
                double r = SwerveSettings.WHEEL_RADIUS.get();
                for (int s = 0; s < inputs.count; s++) {
                    radius.update(inputs.samples[s], r);
                }
            }
            // (m); copy into swerve/wheelRadius.
            Logger.recordOutput("Swerve/WheelRadius/Estimate", radius.estimate());
            // (rad)
            Logger.recordOutput("Swerve/WheelRadius/Turned", radius.turned());
        } else {
            characterizingFor = 0;
            radiusStarted = false;
            radius.stop();
        }
    }

    /** The current wheel-radius estimate (m), NaN until enough turn. */
    double wheelRadiusEstimate() {
        return radius.estimate();
    }
}
