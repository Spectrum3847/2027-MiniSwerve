package frc.spectrumLib.swerve;

import java.nio.ByteBuffer;
import java.nio.channels.FileChannel;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;

/**
 * Remembers the field heading across a robot code restart, and only that. The gyro keeps counting
 * yaw while the code is down, so "field heading = gyro yaw + offset" still holds when it returns.
 *
 * <p>It must never bring back a heading from another time or place, so a saved value is used only
 * if all of these hold:
 *
 * <ul>
 *   <li>the file is in memory-backed storage ({@code /dev/shm}), empty after power-off;
 *   <li>it is less than {@link #MAX_AGE_SECONDS} old on the monotonic clock, so a redeploy minutes
 *       later starts fresh;
 *   <li>its checksum is right (a write cut short by a crash is ignored);
 *   <li>the caller's gyro check passes ({@link Saved#yaw}: a gyro that lost power restarts near
 *       zero).
 * </ul>
 *
 * <p>Cheap enough for the main loop: 40 bytes in place, no allocation. An I/O failure turns it off
 * for the rest of the run. It never throws.
 */
public final class HeadingMemory {
    /** Oldest saved heading still used (s). */
    public static final double MAX_AGE_SECONDS = 30.0;

    private static final long MAGIC = 0x4844474D454D3031L; // "HDGMEM01"
    private static final int SIZE = 40;

    /**
     * A saved heading.
     *
     * @param yawOffset field heading minus gyro yaw (rad)
     * @param yaw the gyro's yaw when it was saved (rad, continuous)
     * @param ageSeconds how long ago it was saved
     */
    public record Saved(double yawOffset, double yaw, double ageSeconds) {}

    private final Path file;
    private final ByteBuffer buffer = ByteBuffer.allocate(SIZE);
    private FileChannel channel;
    private boolean failed;

    /**
     * @param file memory-backed storage such as {@code /dev/shm/x}; null for none (sim, replay)
     */
    public HeadingMemory(Path file) {
        this.file = file;
    }

    /** The heading saved by the previous run, or null if there is none to use. */
    public Saved load() {
        return load(System.nanoTime());
    }

    /** {@link #load()} at a given monotonic time (ns), for tests. */
    Saved load(long nowNanos) {
        if (file == null) {
            return null;
        }
        try {
            byte[] bytes = java.nio.file.Files.readAllBytes(file);
            if (bytes.length != SIZE) {
                return null;
            }
            ByteBuffer b = ByteBuffer.wrap(bytes);
            long magic = b.getLong();
            double yawOffset = b.getDouble();
            double yaw = b.getDouble();
            long savedNanos = b.getLong();
            long sum = b.getLong();
            if (magic != MAGIC || sum != checksum(yawOffset, yaw, savedNanos)) {
                return null;
            }
            double age = (nowNanos - savedNanos) * 1e-9;
            if (!(age >= 0 && age <= MAX_AGE_SECONDS)
                    || !Double.isFinite(yawOffset)
                    || !Double.isFinite(yaw)) {
                return null;
            }
            return new Saved(yawOffset, yaw, age);
        } catch (java.io.IOException | RuntimeException e) {
            return null; // no file is the usual case on a fresh boot
        }
    }

    /**
     * Main loop, a few times a second.
     *
     * @param yawOffset field heading minus gyro yaw (rad)
     * @param yaw the gyro's yaw now (rad)
     */
    public void save(double yawOffset, double yaw) {
        save(yawOffset, yaw, System.nanoTime());
    }

    /** {@link #save(double, double)} at a given monotonic time (ns), for tests. */
    void save(double yawOffset, double yaw, long nowNanos) {
        if (file == null || failed || !Double.isFinite(yawOffset) || !Double.isFinite(yaw)) {
            return;
        }
        try {
            if (channel == null) {
                channel =
                        FileChannel.open(file, StandardOpenOption.CREATE, StandardOpenOption.WRITE);
            }
            buffer.clear();
            buffer.putLong(MAGIC);
            buffer.putDouble(yawOffset);
            buffer.putDouble(yaw);
            buffer.putLong(nowNanos);
            buffer.putLong(checksum(yawOffset, yaw, nowNanos));
            buffer.flip();
            channel.write(buffer, 0);
        } catch (java.io.IOException | RuntimeException e) {
            failed = true;
        }
    }

    public void clear() {
        if (file == null) {
            return;
        }
        try {
            if (channel != null) {
                channel.close();
                channel = null;
            }
            java.nio.file.Files.deleteIfExists(file);
        } catch (java.io.IOException | RuntimeException e) {
        }
    }

    /** Saving is off for this run. */
    public boolean failed() {
        return failed;
    }

    private static long checksum(double yawOffset, double yaw, long nanos) {
        long h = MAGIC;
        h = h * 31 + Double.doubleToLongBits(yawOffset);
        h = h * 31 + Double.doubleToLongBits(yaw);
        h = h * 31 + nanos;
        return h;
    }
}
