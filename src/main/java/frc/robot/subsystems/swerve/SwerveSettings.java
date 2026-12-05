package frc.robot.subsystems.swerve;

import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Pounds;

import frc.robot.config.Hardware;
import frc.spectrumLib.robotsettings.BooleanSetting;
import frc.spectrumLib.robotsettings.DoubleSetting;
import frc.spectrumLib.robotsettings.RobotSettings;
import frc.spectrumLib.robotsettings.SettingGroup;
import frc.spectrumLib.robotsettings.StringSetting;

/**
 * The drivetrain's calibration and gains, in {@code deploy/settings/swerve.json}. Read at boot.
 * Gains are starting points for sim; tune on the robot.
 */
final class SwerveSettings {
    private SwerveSettings() {}

    private static final SettingGroup G = RobotSettings.group("swerve");

    /**
     * CANcoder MagnetOffset per module (rotations). HARD STOP: calibrate on the robot.
     *
     * <p>Sign: the offset is added to the CANcoder's reading, so raising it makes the code think
     * the wheel is further counterclockwise and the wheel ends up further clockwise (from above).
     * One degree is 1/360 = 0.00278 rotations.
     *
     * <p>Toed wheels rotate the robot while driving straight. If it turns counterclockwise driving
     * forward, raise the front offsets and lower the back; driving left, raise the left and lower
     * the right. {@code tools/yaw_drift_fit.py} computes the changes from a carpet log.
     */
    static final DoubleSetting[] MAGNET_OFFSET = {
        G.number("magnetOffsetFL", 0.0, "rot", -1, 1),
        G.number("magnetOffsetFR", 0.0, "rot", -1, 1),
        G.number("magnetOffsetBL", 0.0, "rot", -1, 1),
        G.number("magnetOffsetBR", 0.0, "rot", -1, 1),
    };

    /** Swerve thread and signal rate (Hz). 250 on a CANivore; a CAN 2.0 bus may need 100-200. */
    static final DoubleSetting LOOP_HZ = G.number("loopHz", 250, "Hz", 50, 250);

    /**
     * CANcoder position and velocity frame rate (Hz): what each steer motor fuses. They share one
     * frame, so on a CAN 2.0 bus each 100 Hz costs 400 frames/s for four CANcoders.
     */
    static final DoubleSetting ENCODER_SIGNAL_HZ = G.number("encoderSignalHz", 250, "Hz", 50, 250);

    /**
     * Rate of the log-only signals (Hz): drive torque current and voltage, steer torque current,
     * gyro accelerometer. 0 turns them off. They cost CAN frames: lower this if
     * SystemStats/Network/CAN0/Utilization gets high.
     */
    static final DoubleSetting DIAGNOSTIC_SIGNAL_HZ =
            G.number("diagnosticSignalHz", 100, "Hz", 0, 250);

    /**
     * CTRE FeedbackSensorSource name for each steer motor's CANcoder (anything else is
     * FusedCANcoder):
     *
     * <ul>
     *   <li>"FusedCANcoder" (Pro): the CANcoder's absolute angle blended with the rotor.
     *   <li>"SyncCANcoder" (Pro): control on the rotor, re-synced to the CANcoder.
     *   <li>"RemoteCANcoder": the CANcoder alone, once per frame (rougher steering).
     * </ul>
     *
     * Phoenix 26.70 alpha on SystemCore: Fused flagged the CANcoder data invalid while steering;
     * Remote never did but steered worse.
     */
    static final StringSetting STEER_FEEDBACK = G.string("steerFeedback", "FusedCANcoder");

    static final DoubleSetting WHEEL_RADIUS =
            G.number("wheelRadius", Hardware.MK4iL2.NOMINAL_WHEEL_RADIUS_METERS, "m", 0.04, 0.06);

    /** Module spacing, center to center, both ways (square robot). */
    static final DoubleSetting TRACK =
            G.number("track", Hardware.NOMINAL_TRACK_METERS, "m", 0.2, 1);

    /** Top wheel speed the thread commands (m/s). L2 Falcon FOC free speed is ~4.8. */
    static final DoubleSetting MAX_WHEEL_VELOCITY =
            G.number("maxWheelVelocity", 4.5, "m/s", 0.5, 5.0);

    static final BooleanSetting SETPOINT_GENERATOR = G.bool("setpointGenerator", true);

    /**
     * What the plan limits: "WheelAcceleration" (setpoint generator: each wheel's speed change) or
     * "RobotAcceleration" (RobotAccelerationLimiter: the robot's own acceleration and turn
     * acceleration, so driving straight while spinning is not held back).
     */
    static final StringSetting ACCELERATION_LIMIT =
            G.string("accelerationLimit", "WheelAcceleration");

    static boolean robotAccelerationLimit() {
        return "RobotAcceleration".equals(ACCELERATION_LIMIT.get());
    }

    /**
     * Largest wheel speed change the setpoint generator plans (m/s^2). 30 is above anything the
     * robot can do; traction is protected by the drive slip current, not this. Lower it only for a
     * gentler drive.
     */
    static final DoubleSetting MAX_DRIVE_ACCELERATION =
            G.number("maxDriveAcceleration", 30.0, "m/s^2", 1, 60);

    /** Hold each wheel's planned speed-up to what its motor can give (back-EMF, slip, supply). */
    static final BooleanSetting MOTOR_ACCELERATION_LIMIT = G.bool("motorAccelerationLimit", true);

    /**
     * Share of the planned acceleration's force sent to the drive motors as torque-current
     * feedforward. 1: all of it; 0: off, so a wheel must fall behind before kP supplies current.
     * With the wheels off the floor it is too much, so they run ahead of their setpoints.
     */
    static final DoubleSetting DRIVE_ACCELERATION_FEEDFORWARD =
            G.number("driveAccelerationFeedforward", 1.0, "", 0, 1.5);

    /** Turning inertia as a share of mass x radius^2: ~0.6 evenly spread, more at corners. */
    static final DoubleSetting TURNING_INERTIA_FACTOR =
            G.number("turningInertiaFactor", 0.6, "", 0.2, 1.5);

    /** Fastest module turn planned (rad/s); MK4i free speed is about 29. */
    static final DoubleSetting MAX_STEER_VELOCITY =
            G.number("maxSteerVelocity", 20.0, "rad/s", 2, 30);

    /**
     * Field-relative lookahead (s): aim with heading + yaw rate * this, so driving while spinning
     * goes straight despite module lag. The default suits the WheelAcceleration plan; in sim the
     * RobotAcceleration plan holds its line best at 0.
     */
    static final DoubleSetting ROTATION_LOOKAHEAD =
            G.number("rotationLookahead", 0.04, "s", 0.0, 0.15);

    /** Hold heading while the driver is not turning (see HeadingHold). Off: drivers dislike it. */
    static final BooleanSetting HEADING_HOLD = G.bool("headingHold", false);

    static final DoubleSetting HEADING_HOLD_KP = G.number("headingHoldKP", 3.0, "1/s", 0, 20);

    /** Enough to trim drift, not to steer. */
    static final DoubleSetting HEADING_HOLD_MAX_CORRECTION =
            G.number("headingHoldMaxCorrection", 1.0, "rad/s", 0, 5);

    /** Error past which heading hold accepts the new heading. */
    static final DoubleSetting HEADING_HOLD_RELEASE_DEG =
            G.number("headingHoldReleaseDeg", 10.0, "deg", 1, 90);

    /** Time below headingHoldSettleRate before heading hold captures. */
    static final DoubleSetting HEADING_HOLD_SETTLE_SECONDS =
            G.number("headingHoldSettleSeconds", 0.25, "s", 0, 2);

    static final DoubleSetting HEADING_HOLD_SETTLE_RATE =
            G.number("headingHoldSettleRate", 0.1, "rad/s", 0, 2);

    static final DoubleSetting HEADING_HOLD_MIN_TRANSLATION =
            G.number("headingHoldMinTranslation", 0.2, "m/s", 0, 2);

    /** Phoenix timesync; ignored unless the bus is a CANivore. */
    static final BooleanSetting TIMESYNC = G.bool("timesync", true);

    /**
     * Coast drive and steer once disabled and still for coastDelaySeconds, until the next enable;
     * brake while enabled or still rolling. HARD STOP (brake/coast).
     */
    static final BooleanSetting COAST_ON_DISABLE = G.bool("coastOnDisable", true);

    static final DoubleSetting COAST_DELAY_SECONDS = G.number("coastDelaySeconds", 0.5, "s", 0, 10);

    static final DoubleSetting WHEEL_RADIUS_SPIN =
            G.number("wheelRadiusSpin", 1.5, "rad/s", 0.3, 4);

    /** Module turn-rate change in the setpoint generator, so wheels land on angle (rad/s^2). */
    static final DoubleSetting MAX_STEER_ACCELERATION =
            G.number("maxSteerAcceleration", 300, "rad/s^2", 20, 1000);

    /**
     * Fraction of the computed slip point used for drive slip current and planned acceleration.
     * Raise toward 1 once the real slip point is measured; lower if the wheels spin.
     */
    static final DoubleSetting TRACTION_USE = G.number("tractionUse", 0.97, "", 0.5, 1.0);

    /**
     * How far above the computed slip current the drive limit sits (1: at it). That current assumes
     * a quarter of the robot per wheel; under hard acceleration weight shifts onto fewer wheels,
     * which can push more. HARD STOP (current limit): too high and loaded wheels spin on a hard
     * launch and the battery sags further.
     */
    static final DoubleSetting DRIVE_SLIP_CURRENT_HEADROOM =
            G.number("driveSlipCurrentHeadroom", 1.0, "", 1.0, 1.6);

    static final DoubleSetting MAX_DRIVE_VELOCITY =
            G.number("maxDriveVelocity", 4.0, "m/s", 0.5, 5.0);

    static final DoubleSetting MAX_ANGULAR_VELOCITY =
            G.number("maxAngularVelocity", 8.0, "rad/s", 1, 15);

    static final DoubleSetting DRIVE_KP = G.number("driveKP", 10.0, "A/rps", 0, 100);
    static final DoubleSetting DRIVE_KS = G.number("driveKS", 3.0, "A", 0, 20);

    /**
     * Steer closed-loop output, CTRE ClosedLoopOutputType name: "Voltage" (PositionVoltage with
     * FOC, CTRE's default) or "TorqueCurrentFOC". Each has its own gains below.
     */
    static final StringSetting STEER_CLOSED_LOOP_OUTPUT =
            G.string("steerClosedLoopOutput", "Voltage");

    /** Voltage output gains: CTRE's generated MK4i defaults. */
    static final DoubleSetting STEER_VOLTAGE_KP =
            G.number("steerVoltageKP", 100.0, "V/rot", 0, 500);

    static final DoubleSetting STEER_VOLTAGE_KD = G.number("steerVoltageKD", 0.5, "V/rps", 0, 20);
    static final DoubleSetting STEER_VOLTAGE_KS = G.number("steerVoltageKS", 0.1, "V", 0, 2);
    static final DoubleSetting STEER_VOLTAGE_KV = G.number("steerVoltageKV", 2.66, "V/rps", 0, 10);

    static final DoubleSetting STEER_TORQUE_KP =
            G.number("steerTorqueKP", 1000.0, "A/rot", 0, 5000);

    static final DoubleSetting STEER_TORQUE_KD = G.number("steerTorqueKD", 30.0, "A/rps", 0, 500);
    static final DoubleSetting STEER_TORQUE_KS = G.number("steerTorqueKS", 2.0, "A", 0, 20);

    static boolean steerVoltage() {
        return !"TorqueCurrentFOC".equals(STEER_CLOSED_LOOP_OUTPUT.get());
    }

    /** MotionMagicExpoTorqueCurrentFOC instead of PositionTorqueCurrentFOC. Off until tested. */
    static final BooleanSetting STEER_MOTION_MAGIC_EXPO = G.bool("steerMotionMagicExpo", false);

    /** V per module rps; CTRE's default is 0.12 * steer ratio. */
    static final DoubleSetting STEER_EXPO_KV =
            G.number("steerExpoKv", 0.12 * Hardware.MK4iL2.STEER_RATIO, "V/rps", 0.1, 20);

    /** V per module rps/s; CTRE's default is 1.2 / steer ratio. */
    static final DoubleSetting STEER_EXPO_KA =
            G.number("steerExpoKa", 1.2 / Hardware.MK4iL2.STEER_RATIO, "V/(rps/s)", 0.001, 5);

    /** Weight ready to play with battery and bumpers (lb). Sets slip current, sim. Placeholder. */
    static final DoubleSetting ROBOT_WEIGHT_LBS = G.number("robotWeightLbs", 55.0, "lb", 10, 175);

    static double robotMassKg() {
        return Pounds.of(ROBOT_WEIGHT_LBS.get()).in(Kilograms);
    }

    /** Tire-to-carpet friction: about 1.1 for typical FRC tread, lower for worn or hard tread. */
    static final DoubleSetting TIRE_FRICTION = G.number("tireFriction", 1.1, "", 0.3, 2.0);

    /** Center of gravity height, ready to play (in). Sets sim weight transfer. Placeholder. */
    static final DoubleSetting COG_HEIGHT_INCHES = G.number("cogHeightInches", 6.0, "in", 1, 40);

    /** Bumper outline, front to back (in). Sets where the sim robot hits things. Placeholder. */
    static final DoubleSetting BUMPER_LENGTH_INCHES =
            G.number("bumperLengthInches", 22.0, "in", 10, 40);

    /** Bumper outline, side to side (in). Placeholder. */
    static final DoubleSetting BUMPER_WIDTH_INCHES =
            G.number("bumperWidthInches", 22.0, "in", 10, 40);
}
