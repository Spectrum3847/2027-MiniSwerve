package frc.spectrumLib.vision;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

/**
 * Logged vision inputs: per camera, the raw {@link VisionFrame} bytes that arrived this loop. Raw
 * bytes keep the log small and make replay decode exactly what the robot decoded.
 */
public final class VisionInputs implements LoggableInputs {
    public final String[] cameras;

    public final byte[][] frames;

    public final int[] frameCount;

    public final int[] malformed;

    public VisionInputs(String... cameras) {
        this.cameras = cameras.clone();
        frames = new byte[cameras.length][];
        frameCount = new int[cameras.length];
        malformed = new int[cameras.length];
        for (int i = 0; i < cameras.length; i++) {
            frames[i] = new byte[0];
        }
    }

    @Override
    public void toLog(LogTable table) {
        for (int i = 0; i < cameras.length; i++) {
            table.put(cameras[i] + "/Frames", frames[i]);
            table.put(cameras[i] + "/FrameCount", frameCount[i]);
            table.put(cameras[i] + "/Malformed", malformed[i]);
        }
    }

    @Override
    public void fromLog(LogTable table) {
        for (int i = 0; i < cameras.length; i++) {
            frames[i] = table.get(cameras[i] + "/Frames", new byte[0]);
            frameCount[i] = table.get(cameras[i] + "/FrameCount", 0);
            malformed[i] = table.get(cameras[i] + "/Malformed", 0);
        }
    }
}
