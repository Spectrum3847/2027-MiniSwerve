package frc.robot.subsystems.vision;

import frc.robot.RunMode;
import frc.spectrumLib.robotsettings.BooleanSetting;
import frc.spectrumLib.robotsettings.DoubleSetting;
import frc.spectrumLib.robotsettings.RobotSettings;
import frc.spectrumLib.robotsettings.SettingGroup;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

/**
 * Which cameras exist and where each is mounted. Mounts are measured from the robot's center on the
 * floor: x forward, y left, z up, then roll, pitch (nose-up is negative in WPILib), yaw. No cameras
 * are mounted yet: off on the robot, on in sim, at placeholder mounts.
 */
public final class VisionSettings {
    private VisionSettings() {}

    /** AprilTag field: the 2026 AndyMark field (coprocessor default) until 2027's is released. */
    public static final org.wpilib.fields.Fields FIELD =
            org.wpilib.fields.Fields.FRC_2026_REBUILT_ANDY_MARK;

    /** Camera names: their NetworkTables topics and log keys. */
    private static final String[] CAMERAS = {"front", "back"};

    public record Camera(
            String name,
            BooleanSetting enabled,
            DoubleSetting x,
            DoubleSetting y,
            DoubleSetting z,
            DoubleSetting rollDeg,
            DoubleSetting pitchDeg,
            DoubleSetting yawDeg) {
        public Transform3d robotToCamera() {
            return new Transform3d(
                    x.get(),
                    y.get(),
                    z.get(),
                    new Rotation3d(
                            Math.toRadians(rollDeg.get()),
                            Math.toRadians(pitchDeg.get()),
                            Math.toRadians(yawDeg.get())));
        }
    }

    /** Call at boot, after RobotSettings.start. */
    public static Camera[] cameras() {
        Camera[] out = new Camera[CAMERAS.length];
        double[][] mount = { // placeholders: x, y, z (m), roll, pitch, yaw (deg)
            {0.25, 0, 0.30, 0, -15, 0}, {-0.25, 0, 0.30, 0, -15, 180}
        };
        for (int i = 0; i < CAMERAS.length; i++) {
            SettingGroup g = RobotSettings.group("vision." + CAMERAS[i]);
            double[] m = mount[i];
            out[i] =
                    new Camera(
                            CAMERAS[i],
                            g.bool("enabled", RunMode.CURRENT != RunMode.Mode.REAL),
                            g.number("x", m[0], "m", -1, 1),
                            g.number("y", m[1], "m", -1, 1),
                            g.number("z", m[2], "m", 0, 1.5),
                            g.number("rollDeg", m[3], "deg", -180, 180),
                            g.number("pitchDeg", m[4], "deg", -90, 90),
                            g.number("yawDeg", m[5], "deg", -180, 180));
        }
        return out;
    }
}
