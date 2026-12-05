package frc.robot.config;

import frc.spectrumLib.robotsettings.DoubleSetting;
import frc.spectrumLib.robotsettings.RobotSettings;
import frc.spectrumLib.robotsettings.SettingGroup;

/**
 * How the Pigeon is mounted, in {@code deploy/settings/imu.json}. Names follow Phoenix {@code
 * MountPose*}.
 */
public final class ImuSettings {
    private ImuSettings() {}

    private static final SettingGroup G = RobotSettings.group("imu");

    /** Pigeon rotation from robot-forward, CCW positive. */
    public static final DoubleSetting PIGEON_MOUNT_YAW =
            G.number("pigeonMountPoseYaw", 0.0, "deg", -180, 180);

    public static final DoubleSetting PIGEON_MOUNT_PITCH =
            G.number("pigeonMountPosePitch", 0.0, "deg", -90, 90);

    public static final DoubleSetting PIGEON_MOUNT_ROLL =
            G.number("pigeonMountPoseRoll", 0.0, "deg", -180, 180);
}
