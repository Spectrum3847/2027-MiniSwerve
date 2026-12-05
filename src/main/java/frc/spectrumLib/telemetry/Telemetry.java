package frc.spectrumLib.telemetry;

import java.util.HashMap;
import java.util.Map;
import org.littletonrobotics.junction.Logger;
import org.wpilib.system.Timer;
import org.wpilib.units.Measure;
import org.wpilib.units.Unit;
import org.wpilib.util.WPISerializable;
import org.wpilib.util.struct.StructSerializable;

/**
 * Telemetry and logging facade, backed by AdvantageKit. Every value is an AdvantageKit
 * <em>output</em> ({@link Logger#recordOutput}), so a replay regenerates each key from the code
 * under test.
 *
 * <ul>
 *   <li><b>Main thread only.</b> {@link Logger} is not thread-safe: nothing on a Notifier, the CTRE
 *       odometry thread or a vision callback may call this class.
 *   <li><b>Outputs never drive logic.</b> Decisions read logged inputs ({@link
 *       Logger#processInputs}), or replay diverges.
 *   <li>{@link #log} records to the log only. {@link #logDash} also marks the key as a dashboard
 *       key, which {@link DashboardReceiver} sends to NetworkTables (costs CPU, so only these keys,
 *       unless the {@value #NT_MIRROR_SWITCH_KEY} switch is on).
 * </ul>
 */
public class Telemetry {

    /** {@link #NORMAL} prints only when the global priority is also {@code NORMAL}. */
    public enum PrintPriority {
        NORMAL,
        HIGH
    }

    private static PrintPriority priority = PrintPriority.HIGH;

    private Telemetry() {}

    /** Sets the console print priority. */
    public static void start(PrintPriority priority) {
        Telemetry.priority = priority;
    }

    // ---- Plain log ----

    public static void log(String key, double value) {
        Logger.recordOutput(key, value);
    }

    public static void log(String key, double value, String unit) {
        Logger.recordOutput(key, value, unit);
    }

    public static void log(String key, float value) {
        Logger.recordOutput(key, value);
    }

    public static void log(String key, boolean value) {
        Logger.recordOutput(key, value);
    }

    public static void log(String key, int value) {
        Logger.recordOutput(key, value);
    }

    public static void log(String key, long value) {
        Logger.recordOutput(key, value);
    }

    public static void log(String key, String value) {
        Logger.recordOutput(key, value);
    }

    public static void log(String key, double[] value) {
        Logger.recordOutput(key, value);
    }

    public static void log(String key, boolean[] value) {
        Logger.recordOutput(key, value);
    }

    public static void log(String key, long[] value) {
        Logger.recordOutput(key, value);
    }

    public static void log(String key, int[] value) {
        Logger.recordOutput(key, value);
    }

    public static void log(String key, String[] value) {
        Logger.recordOutput(key, value);
    }

    public static <E extends Enum<E>> void log(String key, E value) {
        Logger.recordOutput(key, value);
    }

    public static <T extends WPISerializable> void log(String key, T value) {
        Logger.recordOutput(key, value);
    }

    @SafeVarargs
    public static <T extends StructSerializable> void log(String key, T... value) {
        Logger.recordOutput(key, value);
    }

    public static <U extends Unit> void log(String key, Measure<U> value) {
        Logger.recordOutputMeasure(key, value);
    }

    // ---- Dashboard tier ----

    /** Mirrors every log entry to NetworkTables. Forced off with the FMS attached. */
    public static final String NT_MIRROR_SWITCH_KEY = "/SmartDashboard/Telemetry/MirrorLogsToNT";

    private static org.littletonrobotics.junction.networktables.LoggedNetworkBoolean mirrorSwitch;

    /** Read by the NT receiver thread; written on the main thread. */
    private static volatile boolean mirrorAll = false;

    /**
     * Call once, after the logger has started.
     *
     * @param mirrorByDefault on in simulation, off on the robot
     */
    public static void startDashboard(boolean mirrorByDefault) {
        mirrorSwitch =
                new org.littletonrobotics.junction.networktables.LoggedNetworkBoolean(
                        NT_MIRROR_SWITCH_KEY, mirrorByDefault);
        mirrorAll = mirrorByDefault;
    }

    public static void periodic() {
        if (mirrorSwitch != null) {
            mirrorAll = mirrorSwitch.get() && !org.wpilib.driverstation.RobotState.isFMSAttached();
        }
    }

    public static boolean isMirroringAll() {
        return mirrorAll;
    }

    /** Dashboard keys as {@code /RealOutputs/<key>}, e.g. {@code /RealOutputs/Hood/Voltage}. */
    private static final java.util.Set<String> dashboardTableKeys =
            java.util.concurrent.ConcurrentHashMap.newKeySet();

    /** For the NT receiver, which walks the whole table every cycle: one lookup, no substring. */
    public static boolean isDashboardTableKey(String tableKey) {
        return dashboardTableKeys.contains(tableKey);
    }

    private static void markDashboard(String key) {
        dashboardTableKeys.add("/RealOutputs/" + key);
    }

    public static void logDash(String key, double value) {
        markDashboard(key);
        log(key, value);
    }

    public static void logDash(String key, double value, String unit) {
        markDashboard(key);
        log(key, value, unit);
    }

    public static void logDash(String key, boolean value) {
        markDashboard(key);
        log(key, value);
    }

    public static void logDash(String key, String value) {
        markDashboard(key);
        log(key, value);
    }

    public static void logDash(String key, long value) {
        markDashboard(key);
        log(key, value);
    }

    // ---- Events ----

    /**
     * AdvantageKit cycle (pinned timestamp) whose events {@link #events} holds. Not {@code
     * RobotLoop}: that advances after the mode init of the same cycle, so a {@code disabledInit}
     * event would be overwritten.
     */
    private static long eventCycle = Long.MIN_VALUE;

    private static final Map<String, java.util.List<String>> events = new HashMap<>();

    /**
     * AdvantageKit keeps one value per key per cycle, so events are accumulated per cycle and
     * recorded as a string array rather than losing all but the last.
     */
    public static void logEvent(String key, String message) {
        long cycle = Logger.getTimestamp();
        if (cycle != eventCycle) {
            eventCycle = cycle;
            events.clear();
        }
        var list = events.computeIfAbsent(key, k -> new java.util.ArrayList<>(2));
        list.add(message);
        Logger.recordOutput(key, list.toArray(new String[0]));
    }

    // ---- Commands, prints ----

    /** Prints if the priority allows; always logged under "Prints" for search. */
    public static void print(String output, PrintPriority priority) {
        String out = "TIME: " + String.format("%.3f", Timer.getTimestamp()) + " || " + output;
        if (priority == PrintPriority.HIGH || Telemetry.priority == PrintPriority.NORMAL) {
            System.out.println(out);
        }
        logEvent("Prints", out);
    }

    public static void print(String output) {
        print(output, PrintPriority.NORMAL);
    }
}
