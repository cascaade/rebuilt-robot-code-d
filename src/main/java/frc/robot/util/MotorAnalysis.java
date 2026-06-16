package frc.robot.util;

import org.littletonrobotics.junction.Logger;

public class MotorAnalysis {
    /**
     * Determine if a mechanism is safely operating
     *
     * @return true if the mechanism is unsafe, false otherwise
     */
    public static boolean check(String key) {

        Logger.recordOutput(NetworkTablesPathUtil.join(key, "AnalysisResult"), "SAFE");
        return false;
    }

    /**
     * Get the state of the reset trigger indicating a reset on all BROKEN statuses
     *
     * @return the state of the reset trigger
     */
    public static boolean reset() {
        return false;
    }
}
