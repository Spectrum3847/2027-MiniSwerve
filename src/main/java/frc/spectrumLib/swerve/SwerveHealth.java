package frc.spectrumLib.swerve;

/** Slow-changing readings, read on the main thread. Arrays are per module, FL FR BL BR. */
public final class SwerveHealth {
    public final boolean[] driveConnected;
    public final boolean[] steerConnected;
    public final boolean[] encoderConnected;
    public boolean pigeonConnected;

    /**
     * Tilt from the Pigeon (rad), WPILib {@code Rotation3d} convention: roll about forward
     * (positive: left side up), pitch about left (positive: nose down). 0 while {@link #tiltOk} is
     * false.
     */
    public double roll;

    public double pitch;

    /** Pigeon connected and all four quaternion signals OK. */
    public boolean tiltOk;

    public final boolean[] driveConfigured;

    public final boolean[] steerConfigured;
    public final boolean[] encoderConfigured;

    /** No FusedSensorOutOfSync or RemoteSensorDataInvalid fault. False: angle is not trusted. */
    public final boolean[] fusedOk;

    /** FusedSensorOutOfSync: rotor and CANcoder disagree (gear or belt skip, moved magnet). */
    public final boolean[] fusedOutOfSync;

    /** RemoteSensorDataInvalid: CANcoder frames missing or bad (wiring, bus load, reboot). */
    public final boolean[] remoteSensorInvalid;

    public final boolean[] magnetOk;

    /** Phoenix MagnetHealthValue names; "Magnet_Orange" (weak) is still used. */
    public final String[] magnetHealth;

    /** CANivore bus with Phoenix timesync. */
    public boolean timesync;

    public long deviceResets;

    /** Steer motor reboots since boot. A count, so a reboot between two readings still shows. */
    public final long[] steerResets;

    /** False after a reboot until the rates are set again. */
    public boolean signalsSet = true;

    /** Brake (false: coast), as last applied. */
    public boolean driveBrake = true;

    public boolean steerBrake = true;

    /** Bits as SwerveStickyFaults.STEER_BITS. */
    public final long[] steerSticky;

    /** Bits as SwerveStickyFaults.ENCODER_BITS. */
    public final long[] encoderSticky;

    /** Phoenix StatusCode name of the boot clear; "not run" in sim. */
    public String stickyClear = "not run";

    /** Firmware versions, read at boot ("major.minor.bugfix.build"). */
    public final String[] driveFirmware;

    public final String[] steerFirmware;
    public final String[] encoderFirmware;

    public String pigeonFirmware = "unknown";

    /** Amps. */
    public final double[] driveStatorCurrent;

    public final double[] steerStatorCurrent;
    public final double[] driveSupplyCurrent;
    public final double[] steerSupplyCurrent;

    /** Celsius. */
    public final double[] driveDeviceTemp;

    public final double[] steerDeviceTemp;

    /** Volts: the highest among connected drive motors, 0 if none. */
    public double supplyVoltage;

    /** Volts at each motor; differences show wiring voltage drop. */
    public final double[] driveSupplyVoltage;

    public final double[] steerSupplyVoltage;

    public SwerveHealth(int modules) {
        driveConnected = new boolean[modules];
        steerConnected = new boolean[modules];
        encoderConnected = new boolean[modules];
        driveConfigured = new boolean[modules];
        steerConfigured = new boolean[modules];
        encoderConfigured = new boolean[modules];
        fusedOk = new boolean[modules];
        fusedOutOfSync = new boolean[modules];
        remoteSensorInvalid = new boolean[modules];
        magnetOk = new boolean[modules];
        magnetHealth = new String[modules];
        steerSticky = new long[modules];
        driveFirmware = new String[modules];
        steerFirmware = new String[modules];
        encoderFirmware = new String[modules];
        java.util.Arrays.fill(driveFirmware, "unknown");
        java.util.Arrays.fill(steerFirmware, "unknown");
        java.util.Arrays.fill(encoderFirmware, "unknown");
        encoderSticky = new long[modules];
        java.util.Arrays.fill(magnetHealth, "Magnet_Invalid");
        driveStatorCurrent = new double[modules];
        steerStatorCurrent = new double[modules];
        driveSupplyCurrent = new double[modules];
        steerSupplyCurrent = new double[modules];
        driveDeviceTemp = new double[modules];
        steerDeviceTemp = new double[modules];
        driveSupplyVoltage = new double[modules];
        steerSupplyVoltage = new double[modules];
        steerResets = new long[modules];
    }
}
