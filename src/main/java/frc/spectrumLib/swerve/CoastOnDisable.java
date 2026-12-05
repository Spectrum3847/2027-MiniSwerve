package frc.spectrumLib.swerve;

/**
 * Brake or coast for the drive and steer motors: brake while enabled and while still moving after a
 * disable, coast once disabled and still for a while so the pit crew can push it.
 *
 * <p>Once coasting it stays coasting until the next enable: re-braking fights the person pushing,
 * and every switch is a config apply on every motor.
 *
 * <p>Pure decision from logged values, so replay agrees.
 */
public final class CoastOnDisable {
    private final double stillSpeed;
    private final double delaySeconds;
    private double stillFor;
    private boolean coasting;

    /**
     * @param stillSpeed wheel speed below which the robot counts as still (m/s)
     * @param delaySeconds how long disabled and still before coasting (s)
     */
    public CoastOnDisable(double stillSpeed, double delaySeconds) {
        this.stillSpeed = stillSpeed;
        this.delaySeconds = delaySeconds;
    }

    /**
     * @param maxWheelSpeed fastest wheel right now (m/s)
     * @param dt loop period (s)
     * @return true for brake, false for coast
     */
    public boolean brake(boolean enabled, double maxWheelSpeed, double dt) {
        if (enabled) {
            stillFor = 0;
            coasting = false;
            return true;
        }
        if (coasting) {
            return false;
        }
        stillFor = maxWheelSpeed < stillSpeed ? stillFor + dt : 0;
        coasting = stillFor >= delaySeconds;
        return !coasting;
    }
}
