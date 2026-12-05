package frc.spectrumLib.hardware;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.hardware.ParentDevice;
import frc.spectrumLib.telemetry.Alert;
import java.util.ArrayList;
import java.util.EnumSet;
import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicIntegerArray;
import java.util.concurrent.atomic.AtomicLong;
import java.util.concurrent.atomic.AtomicLongArray;
import java.util.concurrent.atomic.AtomicReferenceArray;
import java.util.function.Supplier;
import org.wpilib.util.Alert.Level;

/**
 * A mechanism's Phoenix devices, kept configured for the whole match: a device that reboots or
 * misses a config apply is set up again in the background until it works (AGENTS.md "Finish the
 * match").
 *
 * <ul>
 *   <li>Boot: each config applies (blocking, retried), then the signal rates.
 *   <li>Every {@link #poll()} (main thread): a device with {@code hasResetOccurred()} loses its
 *       "configured" flag and the signal rates are redone (they are not saved on the device); every
 *       unconfigured device and the rates are queued on {@link PhoenixBackground}.
 *   <li>A per-device generation counter stops a retry that finishes after a newer reboot from
 *       marking the device configured.
 *   <li>A config refused for good (no Pro licence, a value it does not take, wrong firmware) is not
 *       retried, because each retry rewrites the whole config and the device looks like it keeps
 *       rebooting. One alert instead; a reboot (reflash, licence added) gives fresh tries.
 *   <li>Other failures wait longer between rounds, 0.25 s doubling up to 4 s.
 *   <li>Answering devices go first with full retries. A silent device is queued after them with one
 *       try, so its timeouts do not delay devices a brown-out just brought back.
 * </ul>
 *
 * <p>Flags are atomics: written on the background thread, read on the main thread.
 *
 * <p>Index: {@link #add} | {@link #setSignals} | {@link #configureAtBoot} | {@link #poll} |
 * configDone | updateRefusedAlert | getters
 */
public final class PhoenixDeviceSet {
    private static final int BOOT_TRIES = 5;
    private static final long FIRST_WAIT_NANOS = 250_000_000L;
    private static final long MAX_WAIT_NANOS = 4_000_000_000L;

    /** Answers no retry can change: the device itself has to (reboot, reflash, licence). */
    static final Set<StatusCode> REFUSED_FOR_GOOD =
            EnumSet.of(
                    StatusCode.UsingProFeatureOnUnlicensedDevice,
                    StatusCode.InvalidParamValue,
                    StatusCode.FeatureNotSupported,
                    StatusCode.NotSupported,
                    StatusCode.FirmwareTooOld,
                    StatusCode.FirmwareTooNew,
                    StatusCode.FirmwareVersNotCompatible);

    private record Device(String name, ParentDevice device, Supplier<StatusCode> config) {}

    private final String prefix;
    private final List<Device> devices = new ArrayList<>();
    private AtomicIntegerArray configured = new AtomicIntegerArray(0);
    private AtomicIntegerArray generation = new AtomicIntegerArray(0);
    // Why a device's config is not retried (null while it is), and when its next round may start.
    private AtomicReferenceArray<StatusCode> refused = new AtomicReferenceArray<>(0);
    private AtomicLongArray nextTryNanos = new AtomicLongArray(0);
    private AtomicLongArray waitNanos = new AtomicLongArray(0);
    private final Alert refusedAlert = new Alert("", Level.HIGH);
    private final StringBuilder refusedText = new StringBuilder();
    private String refusedShown = "";
    private boolean[] wasConnected = new boolean[0];
    private Supplier<StatusCode> signals = () -> StatusCode.OK;
    private final AtomicInteger signalsGeneration = new AtomicInteger();
    private volatile boolean signalsSet;
    private final AtomicLong resets = new AtomicLong();
    private volatile SimFaults faults;

    /** {@code prefix} names the background calls, e.g. "Swerve". */
    public PhoenixDeviceSet(String prefix) {
        this.prefix = prefix;
    }

    /**
     * Call before {@link #configureAtBoot}.
     *
     * @param config applies the device's whole config (blocking); used at boot and on every retry
     * @return the device's index, for {@link #configured(int)}
     */
    public int add(String name, ParentDevice device, Supplier<StatusCode> config) {
        Supplier<StatusCode> guarded =
                () ->
                        faults != null && faults.configFails(name)
                                ? StatusCode.TxTimeout
                                : config.get();
        devices.add(new Device(name, device, guarded));
        return devices.size() - 1;
    }

    /** Sim only. */
    public void setSimFaults(SimFaults faults) {
        this.faults = faults;
    }

    public String name(int index) {
        return devices.get(index).name();
    }

    /** Sets every signal's update rate (blocking); redone after any device reboots. */
    public void setSignals(Supplier<StatusCode> signals) {
        this.signals = signals;
    }

    public void configureAtBoot() {
        int n = devices.size();
        configured = new AtomicIntegerArray(n);
        generation = new AtomicIntegerArray(n);
        refused = new AtomicReferenceArray<>(n);
        nextTryNanos = new AtomicLongArray(n);
        waitNanos = new AtomicLongArray(n);
        wasConnected = new boolean[n];
        for (int i = 0; i < n; i++) {
            StatusCode code = tryHard(devices.get(i).config());
            configured.set(i, code.isOK() ? 1 : 0);
            if (REFUSED_FOR_GOOD.contains(code)) {
                refused.set(i, code);
            }
        }
        signalsSet = tryHard(signals).isOK();
        // A new device reports a reset; clear it so boot is not counted as one.
        for (Device d : devices) {
            d.device().hasResetOccurred();
        }
    }

    /** Stops early on OK or a refusal. */
    private static StatusCode tryHard(Supplier<StatusCode> call) {
        StatusCode code = StatusCode.GeneralError;
        for (int t = 0; t < BOOT_TRIES; t++) {
            try {
                code = call.get();
                if (code == null) {
                    code = StatusCode.GeneralError;
                }
                if (code.isOK() || REFUSED_FOR_GOOD.contains(code)) {
                    return code;
                }
            } catch (RuntimeException | LinkageError e) {
                System.err.println("Phoenix config threw at boot: " + e);
                code = StatusCode.GeneralError;
            }
        }
        return code;
    }

    /** Main thread, a few times a second; non-blocking. */
    public void poll() {
        for (int i = 0; i < devices.size(); i++) {
            Device d = devices.get(i);
            boolean reset = d.device().hasResetOccurred();
            if (faults != null && faults.consumeReset(d.name())) {
                reset = true;
            }
            if (reset) {
                configured.set(i, 0);
                // Generation first, then the clears: a round finishing now either writes nothing
                // or undoes its write (configDone).
                generation.incrementAndGet(i);
                clearRetryState(i);
                signalsGeneration.incrementAndGet();
                signalsSet = false;
                resets.incrementAndGet();
            }
        }
        // A device answering again without a reboot tries now, not after its built-up wait.
        for (int i = 0; i < devices.size(); i++) {
            boolean up = connected(i);
            if (up && !wasConnected[i]) {
                waitNanos.set(i, 0);
            }
            wasConnected[i] = up;
        }
        // Answering devices first, with every retry; silent ones after, one try each.
        long now = System.nanoTime();
        for (int pass = 0; pass < 2; pass++) {
            boolean wantConnected = pass == 0;
            for (int i = 0; i < devices.size(); i++) {
                Device d = devices.get(i);
                String name = prefix + "/Config/" + d.name();
                if (configured.get(i) == 0
                        && refused.get(i) == null
                        && (waitNanos.get(i) == 0 || now - nextTryNanos.get(i) >= 0)
                        && connected(i) == wantConnected
                        && !PhoenixBackground.pending(name)) {
                    final int index = i;
                    final int gen = generation.get(i);
                    PhoenixBackground.run(
                            name,
                            d.config(),
                            ok -> configDone(index, gen, ok, PhoenixBackground.result(name)),
                            wantConnected ? PhoenixBackground.TRIES : 1,
                            REFUSED_FOR_GOOD::contains);
                }
            }
        }
        updateRefusedAlert();
        String signalsName = prefix + "/Signals";
        if (!signalsSet && !PhoenixBackground.pending(signalsName)) {
            final int gen = signalsGeneration.get();
            PhoenixBackground.run(
                    signalsName,
                    signals,
                    ok -> {
                        if (ok && signalsGeneration.get() == gen) {
                            signalsSet = true;
                        }
                    });
        }
    }

    private void configDone(int index, int gen, boolean ok, StatusCode code) {
        if (generation.get(index) != gen) {
            return; // it rebooted meanwhile, and that reboot already reset its state
        }
        if (ok) {
            configured.set(index, 1);
            waitNanos.set(index, 0);
            return;
        }
        if (code != null && REFUSED_FOR_GOOD.contains(code)) {
            refused.set(index, code);
        } else {
            long wait =
                    Math.min(MAX_WAIT_NANOS, Math.max(FIRST_WAIT_NANOS, 2 * waitNanos.get(index)));
            nextTryNanos.set(index, System.nanoTime() + wait);
            waitNanos.set(index, wait);
        }
        // A reboot between the check above and these writes already cleared this state, so undo.
        if (generation.get(index) != gen) {
            clearRetryState(index);
        }
    }

    private void clearRetryState(int index) {
        refused.set(index, null);
        waitNanos.set(index, 0);
    }

    /** Rebuilt only on a change. */
    private void updateRefusedAlert() {
        refusedText.setLength(0);
        for (int i = 0; i < devices.size(); i++) {
            StatusCode code = refused.get(i);
            if (code != null) {
                refusedText.append(refusedText.length() == 0 ? "" : ", ");
                refusedText.append(devices.get(i).name()).append(' ').append(code.getName());
            }
        }
        if (!refusedShown.contentEquals(refusedText)) {
            refusedShown = refusedText.toString();
            refusedAlert.setText(
                    prefix + ": config refused, retried after a reboot: " + refusedShown);
            refusedAlert.set(!refusedShown.isEmpty());
        }
    }

    /** Null if the config is being retried (or took). */
    public StatusCode refused(int index) {
        return refused.get(index);
    }

    public boolean configured(int index) {
        return configured.get(index) == 1;
    }

    public boolean connected(int index) {
        Device d = devices.get(index);
        return d.device().isConnected() && (faults == null || !faults.unheard(d.name()));
    }

    public boolean signalsSet() {
        return signalsSet;
    }

    public long resets(int index) {
        return generation.get(index);
    }

    public long resets() {
        return resets.get();
    }
}
