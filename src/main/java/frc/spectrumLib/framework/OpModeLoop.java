package frc.spectrumLib.framework;

/**
 * The running OpMode's per-loop work, run before the scheduler and before subsystems apply their
 * wanted states.
 *
 * <p>An OpMode's {@code periodic()} runs after {@code robotPeriodic()}, so requests made there
 * reach subsystems one loop late. OpModes {@link #set} a step in {@code start()} and {@link #clear}
 * it in {@code end()} instead.
 */
public final class OpModeLoop {
    private Runnable step;

    public void set(Runnable step) {
        this.step = step;
    }

    /** No-op if {@code step} is no longer the running one. */
    public void clear(Runnable step) {
        if (this.step == step) {
            this.step = null;
        }
    }

    public void run() {
        Runnable s = step;
        if (s != null) {
            s.run();
        }
    }
}
