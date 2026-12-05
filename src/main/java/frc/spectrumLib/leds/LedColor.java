package frc.spectrumLib.leds;

/**
 * One LED color for the SpectrumShine board: r, g, b and (RGBW strips only) w, each 0..255 in sRGB
 * terms. The board applies gamma at its output.
 */
public record LedColor(int r, int g, int b, int w) {
    public LedColor {
        r = clamp(r);
        g = clamp(g);
        b = clamp(b);
        w = clamp(w);
    }

    public LedColor(int r, int g, int b) {
        this(r, g, b, 0);
    }

    public static final LedColor BLACK = new LedColor(0, 0, 0);
    public static final LedColor WHITE = new LedColor(255, 255, 255);

    public static final LedColor PURPLE = new LedColor(130, 0, 255);

    /** For real faults and e-stop only: on a robot red reads as broken. */
    public static final LedColor RED = new LedColor(255, 0, 0);

    /** Low battery. */
    public static final LedColor ORANGE = new LedColor(255, 60, 0);

    public static final LedColor YELLOW = new LedColor(255, 180, 0);

    private static int clamp(int v) {
        return Math.max(0, Math.min(255, v));
    }
}
