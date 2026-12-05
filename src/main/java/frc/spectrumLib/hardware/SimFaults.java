package frc.spectrumLib.hardware;

import java.util.Map;
import java.util.TreeMap;
import java.util.concurrent.ConcurrentHashMap;

/**
 * Simulated hardware faults, so degraded behavior can be checked in sim. Phoenix's simulator cannot
 * disconnect one device, so {@link PhoenixDeviceSet}, the drivetrain IO and the physics ask this.
 *
 * <p>Devices are named as {@link PhoenixDeviceSet} names them (e.g. {@code Drive1}). Sim only.
 * Thread-safe: the script sets faults on the main thread; the swerve and background threads read
 * them.
 */
public final class SimFaults {
    public enum Fault {
        /** Power and data lost: no status frames, commands ignored, no torque, configs fail. */
        UNPLUGGED,
        /** Status frames lost, but it still hears and obeys commands. */
        UNHEARD
    }

    private final Map<String, Fault> faults = new ConcurrentHashMap<>();
    private final Map<String, Integer> configFailures = new ConcurrentHashMap<>();
    private final Map<String, Boolean> pendingReset = new ConcurrentHashMap<>();

    public void set(String device, Fault fault) {
        faults.put(device, fault);
    }

    /** Ends a device's fault. Plugging an unplugged device back in reboots it. */
    public void clear(String device) {
        Fault was = faults.remove(device);
        if (was == Fault.UNPLUGGED) {
            pendingReset.put(device, true);
        }
    }

    public void reboot(String device) {
        pendingReset.put(device, true);
    }

    public void failConfigs(String device, int count) {
        configFailures.put(device, count);
    }

    public boolean unheard(String device) {
        return faults.containsKey(device);
    }

    public boolean unpowered(String device) {
        return faults.get(device) == Fault.UNPLUGGED;
    }

    public boolean configFails(String device) {
        if (unpowered(device)) {
            return true;
        }
        Integer left = configFailures.get(device);
        if (left != null && left > 0) {
            configFailures.put(device, left - 1);
            return true;
        }
        return false;
    }

    /** Consumes the reboot. */
    public boolean consumeReset(String device) {
        return pendingReset.remove(device) != null;
    }

    public String[] describe() {
        Map<String, Fault> sorted = new TreeMap<>(faults);
        return sorted.entrySet().stream()
                .map(e -> e.getKey() + ": " + e.getValue())
                .toArray(String[]::new);
    }
}
