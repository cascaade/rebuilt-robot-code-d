package frc.robot.util;

import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.Timer;

import static edu.wpi.first.units.Units.*;

public class TimedCondition {
    private double startTime = Double.NaN;

    private final Time duration;

    public TimedCondition(Time duration) {
        this.duration = duration;
    }

    public boolean update(boolean value) {
        if (!value) {
            startTime = Double.NaN;
            return false;
        }

        if (Double.isNaN(startTime)) {
            startTime = Timer.getFPGATimestamp();
            return false;
        }

        return Seconds.of(Timer.getFPGATimestamp() - startTime).gte(duration);
    }

    public boolean getAsBoolean() {
        return Seconds.of(Timer.getFPGATimestamp() - startTime).gte(duration);
    }

    public void reset() {
        startTime = Double.NaN;
    }
}
