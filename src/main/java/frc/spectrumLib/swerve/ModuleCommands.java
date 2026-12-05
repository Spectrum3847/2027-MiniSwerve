package frc.spectrumLib.swerve;

/**
 * How the swerve thread commands each module's motors, decided by {@link ModuleTrust}. Immutable.
 *
 * <p>A disconnected motor may still be listening, so it keeps its real command at a slow rate. A
 * motor coasts only when its command could do harm (config never applied, so invert unknown; or a
 * drive whose wheel angle is unknown).
 *
 * @param drive per module: send the velocity command (false: coast)
 * @param steer per module: send the position command (false: coast)
 * @param driveSlow per module: drive is disconnected, command at the slow rate only
 * @param steerSlow per module: steer is disconnected, command at the slow rate only
 */
public record ModuleCommands(
        boolean[] drive, boolean[] steer, boolean[] driveSlow, boolean[] steerSlow) {

    public static ModuleCommands allNormal(int modules) {
        boolean[] yes = new boolean[modules];
        java.util.Arrays.fill(yes, true);
        return new ModuleCommands(yes, yes.clone(), new boolean[modules], new boolean[modules]);
    }
}
