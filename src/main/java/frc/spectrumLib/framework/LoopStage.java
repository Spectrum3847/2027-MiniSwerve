package frc.spectrumLib.framework;

import frc.spectrumLib.telemetry.Alert;
import java.util.function.Predicate;
import org.littletonrobotics.junction.Logger;

/**
 * One stage of the robot loop (or an optional part of boot), run so that a throw inside it cannot
 * end the robot program (AGENTS.md "Finish the match"). The throw is counted, logged, alerted and
 * printed (once per distinct fault), and the loop carries on.
 *
 * <p>Catches {@link Throwable}: a {@code StackOverflowError} or {@code NoClassDefFoundError} is no
 * more reason to stop driving than an exception.
 *
 * <p>Main thread only.
 */
public final class LoopStage {
    /** Sim only: makes the named stage throw. */
    private static volatile Predicate<String> injector;

    private final String name;
    private final String faultsKey;
    private final String lastKey;
    private final Alert alert;
    private long faults;
    private long loggedFaults = -1;
    private String lastFault = "";
    private String printed = "";

    /** {@code name} is the stage, for logs and the alert (e.g. "Vision"). */
    public LoopStage(String name) {
        this.name = name;
        faultsKey = "Stages/" + name + "/Faults";
        lastKey = "Stages/" + name + "/LastFault";
        alert = new Alert("", Alert.Level.HIGH);
    }

    public static void setFaultInjector(Predicate<String> shouldThrow) {
        injector = shouldThrow;
    }

    /** Returns false if the stage threw. */
    public boolean run(Runnable stage) {
        boolean ok = true;
        try {
            Predicate<String> inject = injector;
            if (inject != null && inject.test(name)) {
                throw new IllegalStateException("injected fault in " + name);
            }
            stage.run();
        } catch (Throwable t) {
            ok = false;
            record(t);
        }
        if (faults != loggedFaults) {
            try {
                Logger.recordOutput(faultsKey, faults);
                Logger.recordOutput(lastKey, lastFault);
                loggedFaults = faults;
            } catch (Throwable t) {
                // A logging failure must not escape the stage.
            }
        }
        return ok;
    }

    /** Runs a boot step; null (fault recorded) if it threw. */
    public <T> T make(java.util.function.Supplier<T> maker) {
        try {
            Predicate<String> inject = injector;
            if (inject != null && inject.test(name)) {
                throw new IllegalStateException("injected fault in " + name);
            }
            return maker.get();
        } catch (Throwable t) {
            record(t);
            return null;
        }
    }

    private void record(Throwable t) {
        faults++;
        String what;
        try {
            what = t.toString();
        } catch (Throwable inner) {
            what = t.getClass().getName();
        }
        // Only on a new fault: a stage that throws every loop must not flood the console.
        if (!what.equals(lastFault)) {
            lastFault = what;
            try {
                alert.setText(name + " failed, robot still running: " + what);
            } catch (Throwable inner) {
                // A failed alert must not fail the stage.
            }
        }
        if (!what.equals(printed)) {
            printed = what;
            try {
                System.err.println("Stage " + name + " threw (robot keeps running):");
                t.printStackTrace();
            } catch (Throwable inner) {
                // Nothing more to do.
            }
        }
        try {
            alert.set(true);
        } catch (Throwable inner) {
            // As above.
        }
    }

    public long faults() {
        return faults;
    }

    public String lastFault() {
        return lastFault;
    }
}
