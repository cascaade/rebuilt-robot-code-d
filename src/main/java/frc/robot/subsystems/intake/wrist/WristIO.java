package frc.robot.subsystems.intake.wrist;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.*;
import org.littletonrobotics.junction.AutoLog;

import static edu.wpi.first.units.Units.*;

public interface WristIO {
    @AutoLog
    public static class WristIOInputs {
        public Rotation2d position = new Rotation2d();
        public MutAngularVelocity velocity = RadiansPerSecond.mutable(0);

        public MutVoltage appliedVolts = Volts.mutable(0);
        public MutCurrent currentAmps = Amps.mutable(0);
    }

    public default void updateInputs(WristIOInputs inputs) {}

    public default void syncControlConstants() {}

    public default void setClosedLoop(Rotation2d angleSetpoint) {}

    public default void setOpenLoop(Voltage voltage) {}

    public default void resetPosition(Angle angle) {}
}
