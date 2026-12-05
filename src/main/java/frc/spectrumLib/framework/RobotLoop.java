package frc.spectrumLib.framework;

/**
 * Counts robot loops for "once per loop" and "every Nth loop" work without a timer. {@code
 * Robot.robotPeriodic()} calls {@link #next()} first thing.
 *
 * <p>Main robot thread only. The count never advances in unit tests, so once-per-loop caches there
 * refresh exactly once.
 */
public final class RobotLoop {
    private static long count = 0;

    private static double periodSeconds = 0.02;

    private RobotLoop() {}

    public static void next() {
        count++;
    }

    public static long count() {
        return count;
    }

    static void setPeriodSeconds(double seconds) {
        periodSeconds = seconds;
    }

    public static double periodSeconds() {
        return periodSeconds;
    }

    /** True about once every {@code seconds}, so 10 Hz holds if the period changes. */
    public static boolean everySeconds(double seconds) {
        return every((int) Math.max(1, Math.round(seconds / periodSeconds)));
    }

    /** True on every {@code n}th loop (below 1 means every loop); callers in a loop agree. */
    public static boolean every(int n) {
        return n <= 1 || count % n == 0;
    }
}
