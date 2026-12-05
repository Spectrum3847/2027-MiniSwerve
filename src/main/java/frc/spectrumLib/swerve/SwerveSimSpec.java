package frc.spectrumLib.swerve;

/**
 * The physical drivetrain a desktop sim models, beyond {@link PhoenixSwerveConfig}.
 *
 * @param driveMotor SpectrumSim motor name: "KrakenX60FOC" or "Falcon500FOC"
 * @param steerMotor steer motor, same names
 * @param massKg robot weight ready to play (kg)
 * @param steerInertia module inertia about its steer axis (kg m^2)
 * @param steerFriction steer friction (N m per rad/s)
 * @param mx module x positions (m)
 * @param my module y positions (m)
 * @param trueWheelRadius the sim's real wheel radius (m); NaN for the configured one
 * @param cogHeight center of gravity above the floor (m)
 * @param bumperLength bumper outline front to back (m)
 * @param bumperWidth bumper outline side to side (m)
 */
public record SwerveSimSpec(
        String driveMotor,
        String steerMotor,
        double massKg,
        double tireFriction,
        double steerInertia,
        double steerFriction,
        double[] mx,
        double[] my,
        double trueWheelRadius,
        double cogHeight,
        double bumperLength,
        double bumperWidth) {}
