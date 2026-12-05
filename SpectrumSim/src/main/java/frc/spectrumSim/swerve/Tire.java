package frc.spectrumSim.swerve;

/**
 * The tire on carpet: force from slip speed. Force rises linearly with slip to its peak at {@link
 * #PEAK_SLIP}, then falls toward {@link #SLIDING_SHARE} of peak. Slip along and across the wheel is
 * one vector (an isotropic tire): the force opposes it, sized by the curve at the total slip speed.
 * Peak force is the friction coefficient times the load on that wheel.
 */
final class Tire {
    private Tire() {}

    /** Slip speed at which the tire gives its most grip (m/s): a few percent of driving speed. */
    static final double PEAK_SLIP = 0.1;

    /** Grip once fully sliding, as a share of peak (kinetic below static friction). */
    static final double SLIDING_SHARE = 0.85;

    static double gripCurve(double slip) {
        double x = Math.abs(slip) / PEAK_SLIP;
        double share = x <= 1 ? x : slidingFactor(Math.abs(slip));
        return Math.copySign(share, slip);
    }

    static double slidingFactor(double slip) {
        double x = slip / PEAK_SLIP;
        return x <= 1 ? 1.0 : SLIDING_SHARE + (1 - SLIDING_SHARE) * Math.exp(-(x - 1));
    }
}
