package frc.spectrumLib.swerve;

/**
 * One 250 Hz reading of the whole drivetrain, plus what the thread commanded from it. Mutable and
 * reused: nothing allocates after construction.
 */
public final class SwerveSample {
    /**
     * Capture time (s) on the robot's clock (the camera frames' clock): the mean of the signals'
     * Phoenix timestamps, shifted by the measured Phoenix-to-robot clock offset. Not yet checked on
     * SystemCore.
     */
    public double timestamp;

    /** Wheel travel per module (m), with steer coupling removed. */
    public final double[] distance;

    /** Wheel speed per module (m/s). */
    public final double[] velocity;

    /** Module direction (rad, CCW positive, 0 = robot forward). */
    public final double[] angle;

    /** Gyro yaw (rad, CCW positive, continuous: not wrapped). */
    public double yaw;

    /** Gyro yaw rate (rad/s). */
    public double angularVelocityZWorld;

    public boolean allGood;

    public final boolean[] moduleOk;

    public boolean gyroOk;

    /** Fraction of the request the setpoint generator allowed (1 = not limited). */
    public double setpointFraction = 1.0;

    /** Commanded module direction (rad). */
    public final double[] targetAngle;

    /** Commanded wheel speed (m/s), after optimize and cosine scale. */
    public final double[] targetVelocity;

    /** Drive feedforward force along each wheel (N). */
    public final double[] wheelForce;

    /**
     * Each drive motor's torque current (A, signed: negative pushes the wheel backward). 0 when the
     * diagnostic signals are off.
     */
    public final double[] driveCurrent;

    /** Each drive motor's applied voltage (V, signed). 0 when the diagnostic signals are off. */
    public final double[] driveVoltage;

    /** Each steer motor's torque current (A, signed). 0 when the diagnostic signals are off. */
    public final double[] steerCurrent;

    /** Gyro accelerometer (m/s^2), gravity included, in Phoenix's frame. 0 when diagnostics off. */
    public double accelerationX;

    public double accelerationY;
    public double accelerationZ;

    public SwerveSample(int modules) {
        distance = new double[modules];
        velocity = new double[modules];
        angle = new double[modules];
        targetAngle = new double[modules];
        targetVelocity = new double[modules];
        wheelForce = new double[modules];
        driveCurrent = new double[modules];
        driveVoltage = new double[modules];
        steerCurrent = new double[modules];
        moduleOk = new boolean[modules];
    }

    public int modules() {
        return distance.length;
    }

    public void copyFrom(SwerveSample from) {
        timestamp = from.timestamp;
        yaw = from.yaw;
        angularVelocityZWorld = from.angularVelocityZWorld;
        allGood = from.allGood;
        gyroOk = from.gyroOk;
        setpointFraction = from.setpointFraction;
        System.arraycopy(from.moduleOk, 0, moduleOk, 0, moduleOk.length);
        System.arraycopy(from.distance, 0, distance, 0, distance.length);
        System.arraycopy(from.velocity, 0, velocity, 0, velocity.length);
        System.arraycopy(from.angle, 0, angle, 0, angle.length);
        System.arraycopy(from.targetAngle, 0, targetAngle, 0, targetAngle.length);
        System.arraycopy(from.targetVelocity, 0, targetVelocity, 0, targetVelocity.length);
        System.arraycopy(from.wheelForce, 0, wheelForce, 0, wheelForce.length);
        System.arraycopy(from.driveCurrent, 0, driveCurrent, 0, driveCurrent.length);
        System.arraycopy(from.driveVoltage, 0, driveVoltage, 0, driveVoltage.length);
        System.arraycopy(from.steerCurrent, 0, steerCurrent, 0, steerCurrent.length);
        accelerationX = from.accelerationX;
        accelerationY = from.accelerationY;
        accelerationZ = from.accelerationZ;
    }
}
