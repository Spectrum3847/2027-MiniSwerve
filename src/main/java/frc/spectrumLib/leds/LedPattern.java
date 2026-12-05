package frc.spectrumLib.leds;

/**
 * What one slot of a SpectrumShine board shows. Make them once as constants: the per-loop path only
 * compares them.
 *
 * @param color2 only for animations that use one (see {@link ShineAnimation})
 * @param speed 0..255, about 1..256 LEDs per second for moving patterns
 * @param param the animation's own knob (eye size, tail length, wavelength...), 0 for its default
 * @param reverse run the pattern from the far end of the range
 */
public record LedPattern(
        ShineAnimation animation,
        LedColor color1,
        LedColor color2,
        int speed,
        int param,
        boolean reverse) {
    public LedPattern {
        speed = Math.max(0, Math.min(255, speed));
        param = Math.max(0, Math.min(255, param));
    }

    public static final LedPattern OFF =
            new LedPattern(ShineAnimation.OFF, LedColor.BLACK, LedColor.BLACK, 0, 0, false);

    public static LedPattern solid(LedColor color) {
        return new LedPattern(ShineAnimation.SOLID, color, LedColor.BLACK, 0, 0, false);
    }

    public static LedPattern of(ShineAnimation animation, LedColor color, int speed) {
        return new LedPattern(animation, color, LedColor.BLACK, speed, 0, false);
    }

    public static LedPattern of(
            ShineAnimation animation, LedColor color1, LedColor color2, int speed, int param) {
        return new LedPattern(animation, color1, color2, speed, param, false);
    }
}
