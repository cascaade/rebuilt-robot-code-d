package frc.robot.subsystems.shooter;

import edu.wpi.first.units.measure.*;
import org.littletonrobotics.junction.AutoLog;

import static edu.wpi.first.units.Units.*;

public interface ShooterIO {
    @AutoLog
    public static class ShooterIOInputs {
        public MutAngularVelocity velocity = RadiansPerSecond.mutable(0);

        public MutVoltage appliedVolts = Volts.mutable(0);
        public MutCurrent supplyCurrentAmps = Amps.mutable(0);
    }

    default void updateInputs(ShooterIOInputs inputs) {}

    default void syncControlConstants() {}

    public default void setClosedLoop(AngularVelocity velocity) {}

    public default void setOpenLoop(Voltage voltage) {}
}
