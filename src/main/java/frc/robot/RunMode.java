package frc.robot;

import org.wpilib.framework.RobotBase;

/**
 * How this process is running, and the timing every part of the robot shares.
 *
 * <p>Index: {@link Mode} · {@link #CURRENT} · loop rates · {@link #TUNING_MODE}
 */
public final class RunMode {
    private RunMode() {}

    public enum Mode {
        REAL,
        SIM,
        /** Desktop AdvantageKit replay of a log. Nothing touches hardware. */
        REPLAY
    }

    /** Desktop runs replay with {@code -Dminiswerve.replay=true} or {@code MINISWERVE_REPLAY=1}. */
    private static final boolean REPLAY_REQUESTED =
            Boolean.getBoolean("miniswerve.replay")
                    || "1".equals(System.getenv("MINISWERVE_REPLAY"));

    public static final Mode CURRENT =
            RobotBase.isReal() ? Mode.REAL : REPLAY_REQUESTED ? Mode.REPLAY : Mode.SIM;

    /** Main robot loop: 100 Hz. Code reads {@code RobotLoop.periodSeconds()}, not this. */
    public static final double MAIN_LOOP_PERIOD_SECONDS = 0.01;

    /**
     * Main thread real-time priority on the robot, 0 for none. 1 sits below Phoenix's CAN threads
     * (2-3) and fixes late loops on SystemCore; above them CAN starved on the 2026 roboRIO.
     */
    public static final int MAIN_THREAD_RT_PRIORITY = 1;

    /** Dashboards may change Robot Settings while disabled. CI fails a merge to main with it on. */
    public static final boolean TUNING_MODE = false;

    /** Whether hardware, real or simulated, exists: false in replay. */
    public static boolean hasHardware() {
        return CURRENT != Mode.REPLAY;
    }
}
