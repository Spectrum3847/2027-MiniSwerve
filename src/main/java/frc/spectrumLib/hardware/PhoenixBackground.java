package frc.spectrumLib.hardware;

import com.ctre.phoenix6.StatusCode;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * The one place blocking Phoenix calls run while the robot is up: config applies, {@code
 * setPosition}, {@code setUpdateFrequency} and the like can each wait ~100 ms on the CAN bus, so
 * the main loop and the 250 Hz swerve thread never make them. Calls queue on a single daemon
 * thread, in order, with retries. Each call has a name and its latest result is kept for the main
 * loop to log. Boot-time configuration may still block directly.
 *
 * <p>Index: {@link #run} | {@link #result} | {@link #pending} | {@link #logResults}
 */
public final class PhoenixBackground {
    private PhoenixBackground() {}

    /** Default tries per call. */
    public static final int TRIES = 5;

    private static final ExecutorService THREAD =
            Executors.newSingleThreadExecutor(
                    r -> {
                        Thread t =
                                new Thread(
                                        () -> {
                                            // Never real-time: must not compete with the
                                            // robot loop or Phoenix while waiting on the bus.
                                            normalPriority();
                                            r.run();
                                        },
                                        "PhoenixBackground");
                        t.setDaemon(true);
                        return t;
                    });

    private static final Map<String, StatusCode> RESULTS = new ConcurrentHashMap<>();
    private static final Map<String, Integer> PENDING = new ConcurrentHashMap<>();

    private static final Map<String, String> THROWN = new ConcurrentHashMap<>();

    public static String thrown(String name) {
        return THROWN.getOrDefault(name, "");
    }

    /**
     * Queues a blocking Phoenix call, tried up to {@link #TRIES} times until it returns OK.
     *
     * @param name for {@link #result} and logs (e.g. "Swerve/DriveBrake")
     * @param onDone run on the background thread with whether it finally succeeded, or null
     */
    public static void run(
            String name, Supplier<StatusCode> call, java.util.function.Consumer<Boolean> onDone) {
        run(name, call, onDone, TRIES);
    }

    /**
     * {@link #run(String, Supplier, java.util.function.Consumer)} with a number of tries: one for a
     * device that is not answering, so its timeouts do not hold up the calls queued behind it.
     *
     * @param tries at least 1
     */
    public static void run(
            String name,
            Supplier<StatusCode> call,
            java.util.function.Consumer<Boolean> onDone,
            int tries) {
        run(name, call, onDone, tries, code -> false);
    }

    /**
     * {@link #run(String, Supplier, java.util.function.Consumer, int)} that also stops at an answer
     * no retry can change (e.g. a missing licence).
     *
     * @param stopOn true for a failed answer to stop at
     */
    public static void run(
            String name,
            Supplier<StatusCode> call,
            java.util.function.Consumer<Boolean> onDone,
            int tries,
            java.util.function.Predicate<StatusCode> stopOn) {
        final int limit = Math.max(1, tries);
        PENDING.merge(name, 1, Integer::sum);
        THREAD.execute(
                () -> {
                    StatusCode code = StatusCode.StatusCodeNotInitialized;
                    try {
                        for (int t = 0; t < limit; t++) {
                            try {
                                code = call.get();
                            } catch (RuntimeException | LinkageError e) {
                                // A throw is a failed try, not the end of this device.
                                code = StatusCode.GeneralError;
                                THROWN.put(name, e.toString());
                            }
                            if (code != null && (code.isOK() || stopOn.test(code))) {
                                break;
                            }
                        }
                    } finally {
                        // A call left pending would never be queued again.
                        if (code == null) {
                            code = StatusCode.GeneralError;
                        }
                        RESULTS.put(name, code);
                        PENDING.computeIfPresent(name, (k, v) -> v > 1 ? v - 1 : null);
                        if (onDone != null) {
                            try {
                                onDone.accept(code.isOK());
                            } catch (RuntimeException e) {
                                THROWN.put(name, "onDone: " + e);
                            }
                        }
                    }
                });
    }

    @SuppressWarnings("deprecation") // WPILib marks it "know what you are doing"
    private static void normalPriority() {
        try {
            org.wpilib.system.Threads.setCurrentThreadPriority(0);
        } catch (RuntimeException e) {
            // Desktop or a platform without priorities: nothing to undo.
        }
    }

    /** Call at boot, before the main thread goes real-time, so it is not created from it. */
    public static void start() {
        THREAD.execute(() -> {});
    }

    /** Null if the call has not finished yet. */
    public static StatusCode result(String name) {
        return RESULTS.get(name);
    }

    /** Made once so logging each loop does not build strings. */
    private static final Map<String, String[]> KEYS = new ConcurrentHashMap<>();

    /** Main thread only. Output only: logic reads {@link #result} through its own logged inputs. */
    public static void logResults() {
        RESULTS.forEach(
                (name, code) -> {
                    String[] k =
                            KEYS.computeIfAbsent(
                                    name,
                                    n ->
                                            new String[] {
                                                "PhoenixBackground/" + n,
                                                "PhoenixBackground/" + n + "/Thrown"
                                            });
                    Logger.recordOutput(k[0], code.getName());
                    Logger.recordOutput(k[1], THROWN.getOrDefault(name, ""));
                });
    }

    public static boolean pending(String name) {
        return PENDING.containsKey(name);
    }
}
