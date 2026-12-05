package frc.spectrumLib.statemachine;

import frc.spectrumLib.telemetry.Telemetry;
import org.littletonrobotics.junction.Logger;
import org.wpilib.system.Timer;

/**
 * A subsystem's wanted state, chosen each loop from everyone asking for one, and logged.
 *
 * <p>Commands, autos and bindings only <em>ask</em> for a state ({@link #request}); the subsystem's
 * periodic decides what it can do this loop and reports it ({@link #setCurrent}), so the log shows
 * why the robot did something else than asked.
 *
 * <p>A request lasts one loop: askers ask again every loop they still want it. Several can ask at
 * once; the newest wins, and when it stops the state goes back to the one before it that is still
 * asking, then to the default. A command that dies without cleaning up lets go on its own instead
 * of holding its state for the match. {@link #release} lets go at once.
 *
 * <p>The subsystem calls {@link #resolve} once a loop, after the OpMode and the scheduler. A
 * request made after that loop's resolve counts for the next one, so order in the loop does not
 * matter.
 *
 * <p>Logged under {@code <prefix>/State/}, plus an event when the wanted state or its requester
 * changes or an asker stops asking without releasing.
 *
 * <p>Index: {@link #request} | {@link #release} | {@link #resolve} | {@link #setCurrent} | Asker
 *
 * @param <S> the subsystem's state enum
 */
public final class WantedState<S extends Enum<S>> {
    /** One past this replaces the oldest, so the newest ask is never lost. */
    static final int MAX_ASKERS = 8;

    private static final String DEFAULT_REQUESTER = "default";

    private final S defaultState;
    private S wanted;
    private S current;
    private String requester = DEFAULT_REQUESTER;
    private double wantedSince;

    /** Preallocated. */
    private final Asker<S>[] askers;

    private int askerCount;

    /** An asker is alive if it asked since the last resolve. */
    private long resolveCount;

    private long nextStartOrder;

    /** Rebuilt only when it changes, logged every loop. */
    private String[] requestsLog = new String[0];

    private boolean requestsChanged;

    // Log keys, built once: this logs every loop.
    private final String wantedKey;
    private final String currentKey;
    private final String requesterKey;
    private final String secondsKey;
    private final String requestsKey;
    private final String eventsKey;

    @SuppressWarnings("unchecked")
    public WantedState(String prefix, S defaultState) {
        wantedKey = prefix + "/State/Wanted";
        currentKey = prefix + "/State/Current";
        requesterKey = prefix + "/State/Requester";
        secondsKey = prefix + "/State/SecondsInWanted";
        requestsKey = prefix + "/State/Requests";
        eventsKey = prefix + "/State/Events";
        this.defaultState = defaultState;
        this.wanted = defaultState;
        this.current = defaultState;
        askers = new Asker[MAX_ASKERS];
        for (int i = 0; i < MAX_ASKERS; i++) {
            askers[i] = new Asker<>();
        }
    }

    /**
     * Call every loop while the state is wanted. Asking for a different state than last time counts
     * as a new ask, so it becomes the newest.
     *
     * @param requester for the log and {@link #release}; a constant, so asking every loop does not
     *     allocate
     */
    public void request(S state, String requester) {
        int i = find(requester);
        if (i >= 0) {
            Asker<S> asker = askers[i];
            asker.askedAt = resolveCount;
            if (asker.state != state) {
                asker.state = state;
                asker.startOrder = nextStartOrder++;
                requestsChanged = true;
            }
            return;
        }
        if (askerCount == MAX_ASKERS) {
            Telemetry.logEvent(
                    eventsKey,
                    "too many askers; dropped " + askers[oldest()].requester + " for " + requester);
            remove(oldest());
        }
        Asker<S> asker = askers[askerCount++];
        asker.requester = requester;
        asker.state = state;
        asker.askedAt = resolveCount;
        asker.startOrder = nextStartOrder++;
        requestsChanged = true;
    }

    public void release(String requester) {
        int i = find(requester);
        if (i >= 0) {
            remove(i);
        }
    }

    /** Call once a loop, before acting on the result (also {@link #wanted()}). */
    public S resolve() {
        // Drop askers that did not ask since the last resolve: they stopped without releasing.
        for (int i = askerCount - 1; i >= 0; i--) {
            if (askers[i].askedAt != resolveCount) {
                Telemetry.logEvent(
                        eventsKey, askers[i].requester + " stopped asking for " + askers[i].state);
                remove(i);
            }
        }
        resolveCount++;

        int newest = newest();
        S nextState = newest >= 0 ? askers[newest].state : defaultState;
        String nextRequester = newest >= 0 ? askers[newest].requester : DEFAULT_REQUESTER;
        if (nextState != wanted || !nextRequester.equals(requester)) {
            Telemetry.logEvent(eventsKey, wanted + " -> " + nextState + " (" + nextRequester + ")");
            wantedSince = Timer.getTimestamp();
            wanted = nextState;
            requester = nextRequester;
        }
        if (requestsChanged) {
            requestsChanged = false;
            rebuildRequestsLog();
        }
        return wanted;
    }

    public S wanted() {
        return wanted;
    }

    public S current() {
        return current;
    }

    public String requester() {
        return requester;
    }

    public int askerCount() {
        return askerCount;
    }

    public void setCurrent(S state) {
        current = state;
        Logger.recordOutput(wantedKey, wanted);
        Logger.recordOutput(requesterKey, requester);
        Logger.recordOutput(currentKey, current);
        // (s) since wanted or requester last changed
        Logger.recordOutput(secondsKey, Timer.getTimestamp() - wantedSince);
        // "STATE (requester)", oldest first: the last wins.
        Logger.recordOutput(requestsKey, requestsLog);
    }

    private int find(String requester) {
        for (int i = 0; i < askerCount; i++) {
            if (askers[i].requester.equals(requester)) {
                return i;
            }
        }
        return -1;
    }

    private int newest() {
        int best = -1;
        for (int i = 0; i < askerCount; i++) {
            if (best < 0 || askers[i].startOrder > askers[best].startOrder) {
                best = i;
            }
        }
        return best;
    }

    private int oldest() {
        int best = 0;
        for (int i = 1; i < askerCount; i++) {
            if (askers[i].startOrder < askers[best].startOrder) {
                best = i;
            }
        }
        return best;
    }

    private void remove(int i) {
        Asker<S> gone = askers[i];
        askers[i] = askers[askerCount - 1];
        askers[askerCount - 1] = gone;
        gone.requester = null;
        gone.state = null;
        askerCount--;
        requestsChanged = true;
    }

    /** Allocates, but only when the askers change, not every loop. */
    private void rebuildRequestsLog() {
        String[] log = new String[askerCount];
        boolean[] used = new boolean[askerCount];
        for (int n = 0; n < askerCount; n++) {
            int pick = -1;
            for (int i = 0; i < askerCount; i++) {
                if (!used[i] && (pick < 0 || askers[i].startOrder < askers[pick].startOrder)) {
                    pick = i;
                }
            }
            used[pick] = true;
            log[n] = askers[pick].state + " (" + askers[pick].requester + ")";
        }
        requestsLog = log;
    }

    /** Mutable and reused so asking every loop does not allocate. */
    private static final class Asker<S> {
        String requester;
        S state;

        long askedAt;

        long startOrder;
    }
}
