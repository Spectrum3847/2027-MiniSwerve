package frc.spectrumLib.battery;

import frc.spectrumLib.telemetry.Alert;
import org.littletonrobotics.junction.Logger;

/**
 * Warns about a low battery before a match, judged only at rest (disabled for a while, so no sag
 * under load). Alert only; readings outside 6..16 V (no motor reporting) are ignored.
 */
public final class BatteryVoltageCheck {
    private final double lowVolts;
    private final double settleSeconds;
    private final Alert low = new Alert("", Alert.Level.MEDIUM);

    private double disabledSince = Double.NaN;
    private double resting = Double.NaN;
    private double shown = Double.NaN;
    private boolean isLow;

    /**
     * @param lowVolts resting voltage below which to warn (V)
     * @param settleSeconds disabled time before the reading counts as resting (s)
     */
    public BatteryVoltageCheck(double lowVolts, double settleSeconds) {
        this.lowVolts = lowVolts;
        this.settleSeconds = settleSeconds;
    }

    /**
     * @param volts battery voltage from a logged input (V)
     * @param now robot time (s)
     */
    public void periodic(double volts, boolean disabled, double now) {
        if (!disabled) {
            disabledSince = Double.NaN;
        } else if (Double.isNaN(disabledSince)) {
            disabledSince = now;
        }
        boolean settled = !Double.isNaN(disabledSince) && now - disabledSince >= settleSeconds;
        boolean valid = volts >= 6.0 && volts <= 16.0;
        if (settled && valid) {
            resting = volts;
        }
        isLow = !Double.isNaN(resting) && resting < lowVolts;
        // Reword only when the reading moves: no string formatting every loop.
        if (isLow && !(Math.abs(resting - shown) < 0.05)) {
            shown = resting;
            low.setText(String.format("Battery low at rest: %.2f V (swap it)", resting));
        }
        // Stays up through the match once seen, because a low battery does not recover under load.
        low.set(isLow);

        // (V) last resting reading while enabled
        Logger.recordOutput("Battery/RestingVoltage", resting);
        Logger.recordOutput("Battery/Low", isLow);
    }

    public boolean isLow() {
        return isLow;
    }

    /** Volts, NaN until the robot has rested once. */
    public double restingVolts() {
        return resting;
    }
}
