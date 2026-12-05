package frc.robot.opmodes;

import frc.robot.subsystems.swerve.Swerve;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.opmode.OpMode;

/**
 * Pit utility: spins in place to measure the wheel radius until disabled. Estimate is logged at
 * Swerve/WheelRadius/Estimate; copy it to setting swerve/wheelRadius. Run on carpet with room.
 */
public final class WheelRadiusUtility implements OpMode {
    private final Command spin;

    public WheelRadiusUtility(Swerve swerve) {
        spin = swerve.characterizeWheelRadius();
    }

    @Override
    public void start() {
        CommandScheduler.getInstance().schedule(spin);
    }

    @Override
    public void end() {
        spin.cancel();
    }
}
