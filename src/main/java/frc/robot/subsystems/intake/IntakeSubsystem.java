package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.intake.rollers.Rollers;
import frc.robot.subsystems.intake.rollers.RollersIO;
import frc.robot.subsystems.intake.wrist.Wrist;
import frc.robot.subsystems.intake.wrist.WristIO;
import lombok.Getter;
import lombok.Setter;
import org.littletonrobotics.junction.Logger;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.intake.IntakeConstants.WristConstants.WRIST_PULSE_DEPLOY_DURATION;
import static frc.robot.subsystems.intake.IntakeConstants.WristConstants.WRIST_PULSE_STOW_DURATION;

public class IntakeSubsystem extends SubsystemBase {
    public enum WantedState {
        IDLE,
        HOME,
        INTAKE,
        OUTTAKE,
        PULSE,
        STOW,
        SYS_ID
    }

    private enum SystemState {
        IDLING,
        HOMING_WRIST,
        DEPLOYING,
        INTAKING,
        OUTTAKING,
        PULSING,
        STOWING,
        SYS_ID
    }

    @Setter
    private WantedState wantedState = WantedState.IDLE;
    private WantedState previousWantedState = WantedState.IDLE;
    private SystemState systemState = SystemState.IDLING;

    @Getter private final Wrist wrist;
    @Getter private final Rollers rollers;

    public IntakeSubsystem(WristIO wristIO, RollersIO rollersIO) {
        wrist = new Wrist(wristIO);
        rollers = new Rollers(rollersIO);
    }

    private SystemState handleStateTransitions() {
        if (DriverStation.isDisabled()) {
            return SystemState.IDLING;
        }

        if (!hasHomeCompleted() && wantedState != WantedState.HOME) {
            return SystemState.IDLING;
        }

        switch (wantedState) {
            case HOME -> {
                if (!wrist.hasHomeCompleted()) {
                    return SystemState.HOMING_WRIST;
                }
                setWantedState(WantedState.IDLE);
                return SystemState.IDLING;
            }
            case INTAKE -> {
                if (!wrist.hasWristDeployed()) {
                    return SystemState.DEPLOYING;
                }

                return SystemState.INTAKING;
            }
            case OUTTAKE -> {
                if (!wrist.hasWristDeployed()) {
                    return SystemState.DEPLOYING;
                }

                return SystemState.OUTTAKING;
            }
            case PULSE -> {
                return SystemState.PULSING;
            }
            case STOW -> {
                return SystemState.STOWING;
            }
            case SYS_ID -> {
                return SystemState.SYS_ID;
            }
            case IDLE ->  {
                return SystemState.IDLING;
            }
        }

        System.out.printf("Fell through on %s wanted state %s%n", this.getClass().getSimpleName(), wantedState);
        return SystemState.IDLING;
    }

    private void applyStates() {
        switch (systemState) {
            case HOMING_WRIST -> {
                // potential issue but i dont think it will be one:
                //   we set the home state after home has completed causing eternal home loop
                wrist.setWantedState(Wrist.WantedState.HOME);
                rollers.setWantedState(Rollers.WantedState.IDLE);
                return;
            }
            case DEPLOYING -> {
                wrist.setWantedState(Wrist.WantedState.DEPLOY);
                rollers.setWantedState(Rollers.WantedState.IDLE);
                return;
            }
            case INTAKING -> {
                wrist.setWantedState(Wrist.WantedState.DEPLOY);
                rollers.setWantedState(Rollers.WantedState.INTAKE);
                return;
            }
            case OUTTAKING -> {
                wrist.setWantedState(Wrist.WantedState.DEPLOY);
                rollers.setWantedState(Rollers.WantedState.OUTTAKE);
                return;
            }
            case PULSING -> {
                rollers.setWantedState(Rollers.WantedState.IDLE);

                var completion = Timer.getFPGATimestamp() % WRIST_PULSE_DEPLOY_DURATION.plus(WRIST_PULSE_STOW_DURATION).in(Seconds);

                if (completion < WRIST_PULSE_STOW_DURATION.in(Seconds)) {
                    wrist.setWantedState(Wrist.WantedState.STOW);
                } else {
                    wrist.setWantedState(Wrist.WantedState.DEPLOY);
                }
                return;
            }
            case STOWING -> {
                rollers.setWantedState(Rollers.WantedState.IDLE);
                wrist.setWantedState(Wrist.WantedState.STOW);
                return;
            }
            case SYS_ID -> {
                rollers.setWantedState(Rollers.WantedState.SYS_ID);
                wrist.setWantedState(Wrist.WantedState.SYS_ID);
                return;
            }
            case IDLING -> {
                rollers.setWantedState(Rollers.WantedState.IDLE);
                wrist.setWantedState(Wrist.WantedState.IDLE);
                return;
            }
        }

        System.out.printf("Fell through on %s system state %s%n", this.getClass().getSimpleName(), systemState);
        rollers.setWantedState(Rollers.WantedState.IDLE);
        wrist.setWantedState(Wrist.WantedState.IDLE);
    }

    public boolean hasHomeCompleted() {
        return wrist.hasHomeCompleted();
    }

    @Override
    public void periodic() {
        this.systemState = handleStateTransitions();
        applyStates();
        this.previousWantedState = wantedState;

        Logger.recordOutput("Intake/WantedState", wantedState);
        Logger.recordOutput("Intake/SystemState", systemState);

        wrist.periodic();
        rollers.periodic();
    }
}
