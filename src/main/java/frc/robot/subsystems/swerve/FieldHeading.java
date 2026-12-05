package frc.robot.subsystems.swerve;

import frc.spectrumLib.swerve.HeadingMemory;
import frc.spectrumLib.swerve.SwerveInputs;
import frc.spectrumLib.swerve.SwerveOdometry;
import frc.spectrumLib.swerve.SwerveSample;
import frc.spectrumLib.telemetry.Alert;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;

/**
 * Which way "away from the driver" is, and keeping odometry's heading right about it:
 *
 * <ul>
 *   <li><b>Alliance:</b> the last alliance seen is kept, so a reconnect cannot flip a red driver's
 *       sticks.
 *   <li><b>At the start:</b> until first enable (or another heading set) the robot is assumed to
 *       face away from its driver: 0 on blue, pi on red.
 *   <li><b>After a code restart:</b> the heading saved by {@link HeadingMemory} is restored unless
 *       the gyro turned more than the robot could coast meanwhile (a power-cycled gyro restarts
 *       near zero). Saved values are logged inputs, so replay restores the same heading.
 *   <li><b>Back button:</b> {@link #seed} makes the way the robot faces "away from the driver".
 * </ul>
 *
 * <p>Every jump put into odometry's heading is summed in {@link #resets}, so the pose estimator can
 * be fed a heading without them. Main thread.
 */
final class FieldHeading {
    /** Most the gyro may turn while the code is down for a saved heading to be believed (rad). */
    private static final double MAX_TURN_WHILE_DOWN = 4 * Math.PI;

    private static final int RESTORE_LOOPS = 1000;

    private final SwerveOdometry odometry;
    private final HeadingMemory memory;
    private final Runnable onJump;
    private final Alert restoredAlert =
            new Alert("Field heading restored after a code restart", Alert.Level.LOW);
    private Alliance alliance = Alliance.BLUE;
    private double assumedForward;
    private boolean headingSet;
    private boolean restoreDone;
    private int restoreLoops;
    private String restore = "none saved";
    private double resets;
    private double lastGoodYaw = Double.NaN;

    /** {@code onJump} runs whenever the heading is moved (heading hold must let go). */
    FieldHeading(SwerveOdometry odometry, HeadingMemory memory, Runnable onJump) {
        this.odometry = odometry;
        this.memory = memory;
        this.onJump = onJump;
    }

    /** Field heading (rad) that is "away from the driver": 0 blue, pi red; blue until seen. */
    double operatorForward() {
        var now = MatchState.getAlliance();
        if (now.isPresent()) {
            alliance = now.get();
        }
        return alliance == Alliance.RED ? Math.PI : 0.0;
    }

    double resets() {
        return resets;
    }

    /** Once per main loop, after odometry has taken this loop's samples. */
    void update(SwerveInputs inputs, boolean gyroOk, boolean enabled, boolean save) {
        if (inputs.count > 0) {
            SwerveSample last = inputs.samples[inputs.count - 1];
            if (gyroOk && last.gyroOk && Double.isFinite(last.yaw)) {
                lastGoodYaw = last.yaw;
                if (!restoreDone) {
                    restoreDone = true;
                    tryRestore(inputs, last.yaw);
                }
            }
        }
        if (!restoreDone && ++restoreLoops > RESTORE_LOOPS) {
            restoreDone = true;
            if (Double.isFinite(inputs.restoreYawOffset)) {
                restore = "not used: no gyro reading";
            }
        }
        if (!headingSet) {
            if (enabled) {
                headingSet = true; // from here on the heading is the driver's and the gyro's
            } else {
                double forward = operatorForward();
                if (forward != assumedForward) {
                    jumpTo(odometry.heading() + forward - assumedForward);
                    assumedForward = forward;
                }
            }
        }
        // Only a heading set by an enable, Back or a restore is worth bringing back.
        if (save && headingSet && restoreDone && gyroOk && Double.isFinite(lastGoodYaw)) {
            memory.save(odometry.yawOffset(), lastGoodYaw);
        }
        // "restored", or why the saved heading was not used.
        Logger.recordOutput("Swerve/FieldHeading/Restore", restore);
        // (rad)
        Logger.recordOutput("Swerve/FieldHeading/OperatorForward", assumedOrSeen());
        // False while the heading is still the starting guess.
        Logger.recordOutput("Swerve/FieldHeading/Set", headingSet);
    }

    private double assumedOrSeen() {
        return alliance == Alliance.RED ? Math.PI : 0.0;
    }

    private void tryRestore(SwerveInputs inputs, double yaw) {
        if (!Double.isFinite(inputs.restoreYawOffset) || !Double.isFinite(inputs.restoreYaw)) {
            return;
        }
        if (Math.abs(yaw - inputs.restoreYaw) > MAX_TURN_WHILE_DOWN) {
            restore = "not used: gyro yaw moved too far (gyro restarted?)";
            return;
        }
        jumpTo(yaw + inputs.restoreYawOffset);
        headingSet = true;
        restore = "restored";
        restoredAlert.set(true);
    }

    /** The Back button: the way the robot faces now becomes "away from the driver". */
    void seed() {
        jumpTo(operatorForward());
        headingSet = true;
    }

    private void jumpTo(double heading) {
        double before = odometry.heading();
        odometry.resetPose(odometry.x(), odometry.y(), heading);
        resets += odometry.heading() - before;
        onJump.run();
    }
}
