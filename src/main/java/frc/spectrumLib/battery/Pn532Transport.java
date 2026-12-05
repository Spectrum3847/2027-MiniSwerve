package frc.spectrumLib.battery;

import java.io.IOException;

/** Byte pipe to a PN532 in HSU (UART) mode, separate from {@link Pn532} so tests can fake it. */
public interface Pn532Transport extends AutoCloseable {

    void write(byte[] data) throws IOException;

    /** Waits at most {@code timeoutMs} for the first byte; returns bytes read, 0 on timeout. */
    int read(byte[] buf, int timeoutMs) throws IOException;

    void discardInput() throws IOException;

    @Override
    void close();
}
