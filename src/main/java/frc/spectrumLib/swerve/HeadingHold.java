package frc.spectrumLib.swerve;

import org.littletonrobotics.junction.Logger;

/**
 * Holds the robot's heading while the driver is not turning, without fighting a hit: it captures
 * the heading once the turn stick is released and the yaw rate has settled, corrects only while
 * translating and at a limited rate, and re-captures instead of correcting when the error jumps
 * (the robot was hit).
 *
 * <p>Main thread. Reads only logged values, so replay matches.
 */
public final class HeadingHold {
    /** Settings for {@link HeadingHold}. */
    public record Config(
            double kP,
            double maxCorrection,
            double settleSeconds,
            double settleRate,
            double releaseError,
            double minTranslation) {}

    private final String prefix;
    private boolean holding;
    private double target;
    private double settledFor;
    private long releases;

    public HeadingHold(String prefix) {
        this.prefix = prefix;
    }

    /**
     * @param driverTurning the driver is commanding rotation
     * @param translationSpeed commanded translation (m/s)
     * @param heading field heading (rad, continuous)
     * @param yawRate measured yaw rate (rad/s)
     * @param dt loop period (s)
     * @return rotation to add (rad/s), 0 when not holding
     */
    public double calculate(
            Config c,
            boolean driverTurning,
            double translationSpeed,
            double heading,
            double yawRate,
            double dt) {
        double correction = 0;
        double loggedError = 0;
        if (driverTurning) {
            holding = false;
            settledFor = 0;
        } else if (!holding) {
            settledFor = Math.abs(yawRate) < c.settleRate() ? settledFor + dt : 0;
            if (settledFor >= c.settleSeconds()) {
                holding = true;
                target = heading;
            }
        } else {
            double err = SwerveMath.angleModulus(target - heading);
            if (Math.abs(err) > c.releaseError()) {
                // Hit or pushed, so take the new heading instead of steering back.
                target = heading;
                releases++;
                err = 0;
            }
            if (translationSpeed >= c.minTranslation()) {
                correction =
                        Math.max(-c.maxCorrection(), Math.min(c.maxCorrection(), c.kP() * err));
            }
            loggedError = err;
        }
        // (rad), 0 when not holding
        Logger.recordOutput(prefix + "/Error", loggedError);
        Logger.recordOutput(prefix + "/Holding", holding);
        // (rad)
        Logger.recordOutput(prefix + "/Target", target);
        // (rad/s)
        Logger.recordOutput(prefix + "/Correction", correction);
        // Re-captures after a hit, since boot
        Logger.recordOutput(prefix + "/Releases", releases);
        return correction;
    }

    /** Forget the held heading, e.g. after a pose reset. */
    public void reset() {
        holding = false;
        settledFor = 0;
    }
}
