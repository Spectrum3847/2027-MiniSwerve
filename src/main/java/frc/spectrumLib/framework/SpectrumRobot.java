package frc.spectrumLib.framework;

import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.wpilib.command2.CommandScheduler;

/**
 * Base robot class on SystemCore: AdvantageKit's {@link LoggedOpModeRobot}. Robots register their
 * OpModes with {@code addOpMode} in the constructor, passing dependencies through the supplier.
 */
public class SpectrumRobot extends LoggedOpModeRobot {

    /**
     * Loop length above which WPILib prints an overrun warning to the Driver Station. Set high to
     * keep the console quiet; AdvantageKit's {@code LoggedOpModeRobot/*} and {@code Scheduler/*}
     * timings are the record of loop time.
     */
    public static final double LOOP_OVERRUN_WARNING_SECONDS = 0.20;

    /** {@code periodSeconds} is the loop period; SystemCore runs 0.01 (100 Hz) comfortably. */
    public SpectrumRobot(double periodSeconds) {
        super(periodSeconds);
        RobotLoop.setPeriodSeconds(periodSeconds);
        setLoopOverrunWarningTimeout(LOOP_OVERRUN_WARNING_SECONDS);
        CommandScheduler.getInstance().setPeriod(LOOP_OVERRUN_WARNING_SECONDS);
    }
}
