package frc.spectrumLib.battery;

import java.util.Optional;
import java.util.function.Supplier;

/**
 * The battery's NFC tag read through a PN532 on USB serial, on its own low-priority daemon thread:
 * serial I/O never runs on the main loop or the swerve thread.
 *
 * <p>Reads once at boot, then every {@link #POLL_MILLIS} while {@code mayRead} (disabled). A
 * missing or failing reader is reported as an input and retried; it stops nothing else.
 *
 * <p>The thread only publishes an immutable snapshot; {@link #updateInputs} copies it on the main
 * thread, where AdvantageKit logs it.
 */
public final class BatteryTagIOSerial implements BatteryTagIO {
    /** Between reads, and between tries to find the reader (ms). */
    static final int POLL_MILLIS = 2000;

    /** Between tries when the serial library cannot load (ms). */
    static final int NATIVE_RETRY_MILLIS = 30_000;

    private static final int READ_TIMEOUT_MILLIS = 500;

    /** Passive activation retries per search: keeps a read with no tag to tens of ms. */
    private static final int ACTIVATION_RETRIES = 2;

    /** Immutable so the main loop never sees half an update. */
    private record Snapshot(
            boolean readerConnected,
            boolean tagPresent,
            String uid,
            String tagName,
            long reads,
            String error,
            long readNanos) {}

    private volatile Snapshot latest = new Snapshot(false, false, "", "", 0, STARTING, 0);

    static final String STARTING = "starting";

    private volatile boolean mayRead;

    private volatile String readerFirmware = "";

    private long lastReadNanos;
    private final Supplier<Optional<String>> findPort;
    private final PortOpener open;
    private long reads;

    /** Seam for tests. */
    interface PortOpener {
        Pn532Transport open(String port) throws Exception;
    }

    public BatteryTagIOSerial() {
        this(SerialTransport::findReaderPort, SerialTransport::new, true);
    }

    BatteryTagIOSerial(Supplier<Optional<String>> findPort, PortOpener open, boolean start) {
        this.findPort = findPort;
        this.open = open;
        if (start) {
            Thread t = new Thread(this::run, "BatteryTag");
            t.setDaemon(true);
            t.setPriority(Thread.MIN_PRIORITY);
            t.start();
        }
    }

    @Override
    public void updateInputs(BatteryTagInputs inputs, boolean mayRead) {
        this.mayRead = mayRead;
        Snapshot s = latest;
        inputs.readerConnected = s.readerConnected();
        inputs.tagPresent = s.tagPresent();
        inputs.uid = s.uid();
        inputs.tagName = s.tagName();
        inputs.reads = s.reads();
        inputs.error = s.error();
        inputs.readerFirmware = readerFirmware;
        // Wall time as a logged input: replay reads it back.
        inputs.secondsSinceRead =
                s.readNanos() == 0 ? -1 : (System.nanoTime() - s.readNanos()) * 1e-9;
    }

    private void run() {
        while (!Thread.currentThread().isInterrupted()) {
            int waitMillis;
            try {
                waitMillis = cycle();
            } catch (Throwable t) {
                // Never let the thread die silently: the robot would keep showing the last read.
                disconnected("reader thread: " + t);
                waitMillis = POLL_MILLIS;
            }
            if (!sleep(waitMillis)) {
                return;
            }
        }
    }

    /** Finds and opens the reader, reads until it fails; returns the wait before retrying (ms). */
    int cycle() {
        Optional<String> port;
        try {
            port = findPort.get();
        } catch (LinkageError e) {
            // jSerialComm's native library did not load on this machine.
            disconnected("serial library unavailable: " + e);
            return NATIVE_RETRY_MILLIS;
        } catch (RuntimeException e) {
            disconnected("listing serial ports: " + e);
            return POLL_MILLIS;
        }
        if (port.isEmpty()) {
            disconnected("no reader on USB");
            return POLL_MILLIS;
        }
        try (Pn532 reader = new Pn532(open.open(port.get()))) {
            readerFirmware = reader.begin(ACTIVATION_RETRIES).toString();
            boolean first = true;
            while (true) {
                if (first || mayRead) {
                    read(reader);
                    first = false;
                }
                if (!sleep(POLL_MILLIS)) {
                    return 0;
                }
            }
        } catch (LinkageError e) {
            disconnected("serial library unavailable: " + e);
            return NATIVE_RETRY_MILLIS;
        } catch (Exception e) {
            // Unplugged, browned out or busy: report it and reopen.
            disconnected(port.get() + ": " + e.getMessage());
            return POLL_MILLIS;
        }
    }

    /** One tag search; throws when the reader stops answering. */
    void read(Pn532 reader) throws Exception {
        Optional<TagInfo> tag = reader.readTag(READ_TIMEOUT_MILLIS, true);
        reads++;
        lastReadNanos = System.nanoTime();
        latest =
                new Snapshot(
                        true,
                        tag.isPresent(),
                        tag.map(TagInfo::uidHex).orElse(""),
                        tag.map(TagInfo::name).map(String::strip).orElse(""),
                        reads,
                        "",
                        lastReadNanos);
    }

    private void disconnected(String error) {
        latest =
                new Snapshot(
                        false,
                        false,
                        "",
                        "",
                        reads,
                        error == null ? "unknown" : error,
                        lastReadNanos);
    }

    /** Returns false if interrupted (the thread should stop). */
    private static boolean sleep(int millis) {
        if (millis <= 0) {
            return !Thread.currentThread().isInterrupted();
        }
        try {
            Thread.sleep(millis);
            return true;
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return false;
        }
    }
}
