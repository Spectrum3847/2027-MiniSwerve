package frc.robot.opmodes;

import frc.robot.subsystems.swerve.Swerve;
import frc.spectrumLib.framework.OpModeLoop;
import frc.spectrumLib.robotsettings.DoubleSetting;
import frc.spectrumLib.robotsettings.RobotSettings;
import frc.spectrumLib.robotsettings.SettingGroup;
import org.wpilib.opmode.OpMode;

/** Demo driving: the pilot's bindings with speed, acceleration and turn rate capped. */
public final class DemoTeleop implements OpMode {
    /** Demo caps. Settings are made at boot, not when a mode is picked. */
    public record Limits(
            DoubleSetting speed, DoubleSetting accel, DoubleSetting turn, DoubleSetting turnAccel) {
        public static Limits fromSettings() {
            SettingGroup g = RobotSettings.group("demo");
            return new Limits(
                    g.number("maxSpeed", 1.5, "m/s", 0.2, 5),
                    g.number("maxAccel", 3.0, "m/s^2", 0.5, 20),
                    g.number("maxTurn", 3.0, "rad/s", 0.5, 15),
                    g.number("maxTurnAccel", 6.0, "rad/s^2", 0.5, 60));
        }
    }

    private final Swerve swerve;
    private final Limits limits;
    private final OpModeLoop loop;
    private final Runnable step = this::step;

    public DemoTeleop(Swerve swerve, Limits limits, OpModeLoop loop) {
        this.swerve = swerve;
        this.limits = limits;
        this.loop = loop;
    }

    @Override
    public void start() {
        loop.set(step);
    }

    @Override
    public void end() {
        loop.clear(step);
    }

    private void step() {
        swerve.limitDrive(
                limits.speed().get(),
                limits.accel().get(),
                limits.turn().get(),
                limits.turnAccel().get());
    }
}
