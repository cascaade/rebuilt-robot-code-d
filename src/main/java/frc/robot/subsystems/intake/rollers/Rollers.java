package frc.robot.subsystems.intake.rollers;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.util.TimedCondition;
import lombok.Getter;
import lombok.Setter;
import org.littletonrobotics.junction.Logger;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.intake.IntakeConstants.RollerConstants.*;

public class Rollers extends SubsystemBase {
    public enum WantedState {
        IDLE,
        INTAKE,
        OUTTAKE,
        SYS_ID
    }

    private enum SystemState {
        IDLING,
        INTAKING,
        OUTTAKING,
        JAMMED,
        SYS_ID
    }

    @Setter
    private WantedState wantedState = WantedState.IDLE;
    private WantedState previousWantedState = WantedState.IDLE;
    private SystemState systemState = SystemState.IDLING;

    private TimedCondition jamDetector = new TimedCondition(ROLLERS_JAM_DURATION);

    @Getter
    private final SysIdRoutine sysIdRoutine;

    private final RollersIO rollersIO;
    private final RollersIOInputsAutoLogged rollersIOInputs = new RollersIOInputsAutoLogged();

    public Rollers(RollersIO rollersIO) {
        this.rollersIO = rollersIO;
        this.sysIdRoutine = new SysIdRoutine(
            new SysIdRoutine.Config(),
            new SysIdRoutine.Mechanism(rollersIO::setOpenLoop, null, this)
        );
    }

    private SystemState handleStateTransitions() {
        boolean jammed =
            switch (wantedState) {
                case INTAKE, OUTTAKE -> jamDetector.update(
                    rollersIOInputs.velocity.isNear(RadiansPerSecond.of(0), ROLLERS_JAM_THRESHOLD)
                );
                default -> {
                    jamDetector.reset();
                    yield false;
                }
            };

        if (jammed) {
            return SystemState.JAMMED;
        }

        switch (wantedState) {
            case INTAKE -> {
                return SystemState.INTAKING;
            }
            case OUTTAKE -> {
                return SystemState.OUTTAKING;
            }
            case SYS_ID -> {
                if (DriverStation.isTestEnabled()) return SystemState.SYS_ID;
                else return SystemState.IDLING;
            }
            case IDLE -> {
                return SystemState.IDLING;
            }
        }

        System.out.printf("Fell through on %s wanted state %s%n", this.getClass().getSimpleName(), wantedState);
        return SystemState.IDLING;
    }

    private void applyStates() {
        switch (systemState) {
            case INTAKING -> {
                rollersIO.setClosedLoop(ROLLERS_INTAKE_SPEED);
                return;
            }

            case OUTTAKING -> {
                rollersIO.setClosedLoop(ROLLERS_OUTTAKE_SPEED);
                return;
            }

            case SYS_ID, JAMMED -> {
                return;
            }

            case IDLING -> {
                rollersIO.setOpenLoop(Volts.of(0));
                return;
            }
        }

        System.out.printf("Fell through on %s system state %s%n", this.getClass().getSimpleName(), systemState);
        rollersIO.setOpenLoop(Volts.of(0));
    }

    public void periodic() {
        this.systemState = handleStateTransitions();
        applyStates();
        this.previousWantedState = wantedState;

        Logger.recordOutput("Intake/Rollers/WantedState", wantedState);
        Logger.recordOutput("Intake/Rollers/SystemState", systemState);

        rollersIO.updateInputs(rollersIOInputs);
        Logger.processInputs("Intake/Rollers", rollersIOInputs);
        rollersIO.syncControlConstants();
    }
}
