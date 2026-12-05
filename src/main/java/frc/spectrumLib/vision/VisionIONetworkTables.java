package frc.spectrumLib.vision;

import java.io.ByteArrayOutputStream;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.RawSubscriber;

/**
 * Frames from the coprocessor (or the desktop sim) on NetworkTables, one raw value per frame on
 * {@link VisionFrame#topic}. Queued, so none is lost between loops.
 *
 * <p>A loop's frames are logged joined end to end and the decoder finds each end from its own
 * header, so only whole frames are joined: a short one would borrow the next frame's bytes and a
 * long one would put every later frame out of step. Anything else is dropped and counted.
 */
public final class VisionIONetworkTables implements VisionIO {
    /** Per camera: half a second at 60 fps. */
    public static final int QUEUE = 32;

    private final RawSubscriber[] subscribers;
    private final ByteArrayOutputStream buffer = new ByteArrayOutputStream(4096);

    public VisionIONetworkTables(String... cameras) {
        var nt = NetworkTableInstance.getDefault();
        subscribers = new RawSubscriber[cameras.length];
        for (int i = 0; i < cameras.length; i++) {
            subscribers[i] =
                    nt.getRawTopic(VisionFrame.topic(cameras[i]))
                            .subscribe(
                                    VisionFrame.TYPE,
                                    new byte[0],
                                    PubSubOption.pollStorage(QUEUE),
                                    PubSubOption.SEND_ALL,
                                    PubSubOption.KEEP_DUPLICATES);
        }
    }

    @Override
    public void updateInputs(VisionInputs inputs) {
        for (int i = 0; i < subscribers.length; i++) {
            byte[][] queued = subscribers[i].readQueueValues();
            buffer.reset();
            int kept = 0;
            for (byte[] frame : queued) {
                if (isOneFrame(frame)) {
                    buffer.write(frame, 0, frame.length);
                    kept++;
                }
            }
            inputs.frames[i] = buffer.toByteArray();
            inputs.frameCount[i] = kept;
            inputs.malformed[i] = queued.length - kept;
        }
    }

    static boolean isOneFrame(byte[] bytes) {
        if (bytes.length < VisionFrame.HEADER_BYTES) {
            return false;
        }
        int version = bytes[0] & 0xff;
        int kind = bytes[1] & 0xff;
        int count = (bytes[2] & 0xff) | ((bytes[3] & 0xff) << 8);
        int each =
                kind == VisionFrame.KIND_TAGS
                        ? VisionFrame.TAG_BYTES
                        : kind == VisionFrame.KIND_OBJECTS ? VisionFrame.OBJECT_BYTES : -1;
        return version == VisionFrame.VERSION
                && each > 0
                && bytes.length == VisionFrame.HEADER_BYTES + count * each;
    }
}
