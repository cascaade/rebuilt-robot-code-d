package frc.robot.subsystems.intake.rollers;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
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

    private double rollersJamTimestamp = Double.NaN;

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
        switch (wantedState) {
            case INTAKE -> {
                if (rollersIOInputs.velocity.lt(ROLLERS_INTAKE_JAM_THRESHOLD)) {
                    if (Double.isNaN(rollersJamTimestamp)) {
                        rollersJamTimestamp = Timer.getFPGATimestamp();
                    } else if (Seconds.of(Timer.getFPGATimestamp() - rollersJamTimestamp).gt(ROLLERS_JAM_DURATION)) {
                        return SystemState.JAMMED;
                    }
                } else {
                    rollersJamTimestamp = Double.NaN;
                }

                return SystemState.INTAKING;
            }
            case OUTTAKE -> {
                if (rollersIOInputs.velocity.lt(ROLLERS_OUTTAKE_JAM_THRESHOLD)) {
                    if (Double.isNaN(rollersJamTimestamp)) {
                        rollersJamTimestamp = Timer.getFPGATimestamp();
                    } else if (Seconds.of(Timer.getFPGATimestamp() - rollersJamTimestamp).gt(ROLLERS_JAM_DURATION)) {
                        return SystemState.JAMMED;
                    }
                } else {
                    rollersJamTimestamp = Double.NaN;
                }

                return SystemState.OUTTAKING;
            }
            case SYS_ID -> {
                if (DriverStation.isTestEnabled()) return SystemState.SYS_ID;
                else return SystemState.IDLING;
            }
            default -> {
                System.out.printf("Fell through on %s wanted state %s%n", this.getClass().getSimpleName(), wantedState);
                return SystemState.IDLING;
            }
        }
    }

    private void applyStates() {
        switch (systemState) {
            case INTAKING -> rollersIO.setClosedLoop(ROLLERS_INTAKE_SPEED);

            case OUTTAKING -> rollersIO.setClosedLoop(ROLLERS_OUTTAKE_SPEED);

            case SYS_ID -> {}

            default -> {
                System.out.printf("Fell through on %s system state %s%n", this.getClass().getSimpleName(), systemState);
                rollersIO.setOpenLoop(Volts.of(0));
            }
        }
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
