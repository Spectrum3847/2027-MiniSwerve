package frc.spectrumLib.telemetry;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.concurrent.CopyOnWriteArrayList;
import org.littletonrobotics.junction.Logger;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringArrayPublisher;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.system.Timer;

/**
 * A WPILib {@link org.wpilib.util.Alert} that is also logged and shown on Elastic.
 *
 * <p>WPILib 2027 alpha-6 sends alerts to the Driver Station through the HAL only: nothing reaches
 * {@code /SmartDashboard/Alerts} for Elastic, and there is no API to list them for AdvantageKit.
 * This subclass keeps its own registry; {@link #periodic()} logs the active alerts (newest first)
 * and republishes them for Elastic.
 *
 * <p>Drop-in: same constructors and methods.
 */
public class Alert extends org.wpilib.util.Alert {
    private static final List<Alert> ALL = new CopyOnWriteArrayList<>();

    // WPILib needs an id unique within the group; many alerts share text.
    private static final java.util.concurrent.atomic.AtomicInteger IDS =
            new java.util.concurrent.atomic.AtomicInteger();

    private static String nextId() {
        return "alert" + IDS.incrementAndGet();
    }

    private final Level level;
    private boolean active;
    private String text;
    private double activeSinceSeconds;

    private static NetworkTable table;
    private static StringArrayPublisher errors;
    private static StringArrayPublisher warnings;
    private static StringArrayPublisher infos;
    private static StringPublisher type;

    /** Set when an alert turns on or off or changes text, so most loops publish nothing. */
    private static volatile boolean dirty = true;

    /** At the last {@link #periodic()}, by level ordinal. */
    private static final int[] ACTIVE_COUNTS = new int[Level.values().length];

    /** Active at the last {@link #periodic()}, for code that reacts to any alert (the LEDs). */
    public static int activeCount(Level level) {
        return ACTIVE_COUNTS[level.ordinal()];
    }

    private boolean reported;

    public Alert(String text, Level level) {
        super(nextId(), text, level);
        this.level = level;
        this.text = text;
        ALL.add(this);
    }

    /** {@code group} is kept for WPILib compatibility; Elastic shows one list. */
    public Alert(String group, String text, Level level) {
        super(group, nextId(), text, level);
        this.level = level;
        this.text = text;
        ALL.add(this);
    }

    @Override
    public void set(boolean on) {
        if (on && !active) {
            activeSinceSeconds = Timer.getTimestamp();
        }
        if (on != active) {
            dirty = true;
        }
        active = on;
        super.set(on);
    }

    @Override
    public void setText(String newText) {
        if (active && !newText.equals(text)) {
            dirty = true;
        }
        text = newText;
        super.setText(newText);
    }

    @Override
    public void close() {
        dirty = true;
        ALL.remove(this);
        super.close();
    }

    private static String[] active(Level level) {
        List<Alert> list = new ArrayList<>();
        for (Alert a : ALL) {
            if (a.active && a.level == level) {
                list.add(a);
            }
        }
        list.sort(Comparator.comparingDouble((Alert a) -> a.activeSinceSeconds).reversed());
        String[] out = new String[list.size()];
        for (int i = 0; i < out.length; i++) {
            out[i] = list.get(i).text;
        }
        return out;
    }

    /** Call every loop. */
    public static void periodic() {
        if (!dirty) {
            return; // The log and NetworkTables keep the last published values.
        }
        dirty = false;
        for (Alert a : ALL) {
            if (a.active && !a.reported) {
                Telemetry.logEvent("Events", "alert " + a.level + ": " + a.text);
            } else if (!a.active && a.reported) {
                Telemetry.logEvent("Events", "alert cleared: " + a.text);
            }
            a.reported = a.active;
        }
        String[] e = active(Level.HIGH);
        String[] w = active(Level.MEDIUM);
        String[] i = active(Level.LOW);
        ACTIVE_COUNTS[Level.HIGH.ordinal()] = e.length;
        ACTIVE_COUNTS[Level.MEDIUM.ordinal()] = w.length;
        ACTIVE_COUNTS[Level.LOW.ordinal()] = i.length;
        Logger.recordOutput("Alerts/Errors", e);
        Logger.recordOutput("Alerts/Warnings", w);
        Logger.recordOutput("Alerts/Infos", i);
        if (table == null) {
            table = NetworkTableInstance.getDefault().getTable("SmartDashboard/Alerts");
            type = table.getStringTopic(".type").publish();
            type.set("Alerts");
            errors = table.getStringArrayTopic("errors").publish();
            warnings = table.getStringArrayTopic("warnings").publish();
            infos = table.getStringArrayTopic("infos").publish();
        }
        errors.set(e);
        warnings.set(w);
        infos.set(i);
    }
}
