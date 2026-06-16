package frc.robot.subsystems.swerve;

import com.ctre.phoenix6.*;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;

public class GyroIOPigeon implements GyroIO {
    private final Pigeon2 pigeon;
    private final StatusSignal<Angle> yaw;
    private final StatusSignal<AngularVelocity> yawVelocity;

    public GyroIOPigeon() {
        pigeon = new Pigeon2(SwerveConstants.pigeonCANID);
        pigeon.getConfigurator().apply(new Pigeon2Configuration());
        pigeon.reset();
        pigeon.optimizeBusUtilization();

        yaw = pigeon.getYaw();
        yawVelocity = pigeon.getAngularVelocityZWorld();

        // security to make sure we aren't getting stale frames
        BaseStatusSignal.setUpdateFrequencyForAll(
            100,
            yaw, yawVelocity
        );
        pigeon.optimizeBusUtilization();
    }

    @Override
    public void updateInputs(GyroIOInputs inputs) {
        inputs.connected = BaseStatusSignal.refreshAll(yaw, yawVelocity).equals(StatusCode.OK);
        inputs.yawPosition = Rotation2d.fromDegrees(yaw.getValueAsDouble());
        inputs.yawVelocityRadPerSec = Units.degreesToRadians(yawVelocity.getValueAsDouble());
    }

    @Override
    public void zeroGyro() {
        pigeon.reset();
    }
}
