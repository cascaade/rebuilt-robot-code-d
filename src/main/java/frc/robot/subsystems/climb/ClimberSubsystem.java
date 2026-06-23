package frc.robot.subsystems.climb;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.MutAngle;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import lombok.Setter;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import java.util.function.BooleanSupplier;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.climb.ClimbConstants.*;

public class ClimberSubsystem extends SubsystemBase {
    private enum WantedState {
        IDLE,
        HOME,
        STOW,
        MOVE_TO_POSITION,
        WINCH_READY,
        MANUAL_CLIMB,
        LOCKED
    }

    private enum SystemState {
        IDLING,
        HOMING,
        STOWED,
        MOVING_TO_POSITION,
        READYING,
        WINCH_READY,
        MANUAL_CLIMBING,
        LOCKED
    }

    @Setter
    private WantedState wantedState = WantedState.IDLE;
    private WantedState previousWantedState = WantedState.IDLE;
    private SystemState systemState = SystemState.IDLING;

    private double climberHomeTimestamp = Double.NaN;
    private boolean isClimberHomed = false;

    private MutAngle setpointPosition = Radians.mutable(0);

    public final ClimbIO climbIO;
    public final ClimbIOInputsAutoLogged climbIOInputs = new ClimbIOInputsAutoLogged();

    LoggedNetworkNumber volts = new LoggedNetworkNumber("Climber/Volts", 0);

    public ClimberSubsystem(ClimbIO climbIO) {
        this.climbIO = climbIO;
    }

    public Command runExtend() {
        return run(() -> {
            climbIO.setClosedLoop(ClimbPose.EXTENDED.getSetpoint());
        });
    }

    public Command runRetract() {
        return run(() -> {
            climbIO.setClosedLoop(ClimbPose.RETRACTED.getSetpoint());
        });
    }

    public Command runClimb(
        BooleanSupplier posSupplier,
        BooleanSupplier negSupplier
    ) {
        return run(() -> {
            if (posSupplier.getAsBoolean() && negSupplier.getAsBoolean()) {
                climbIO.setOpenLoop(Volts.of(0));
                Logger.recordOutput("Climber/SetpointVolts", 0);
            } else if (posSupplier.getAsBoolean()) {
                climbIO.setOpenLoop(Volts.of(volts.get()));
                Logger.recordOutput("Climber/SetpointVolts", volts.get());
            } else if (negSupplier.getAsBoolean()) {
                climbIO.setOpenLoop(Volts.of(-volts.get()));
                Logger.recordOutput("Climber/SetpointVolts", -volts.get());
            } else {
                climbIO.setOpenLoop(Volts.of(0));
                Logger.recordOutput("Climber/SetpointVolts", 0);
            }
        });
    }

    private SystemState handleStateTransitions() {
        if (!isClimberHomed && wantedState != WantedState.HOME) {
            return SystemState.IDLING;
        }

        if (previousWantedState == WantedState.HOME && wantedState != WantedState.HOME) {
            climberHomeTimestamp = Double.NaN;
        }

        switch (wantedState) {
            case HOME -> {
                if (previousWantedState != WantedState.HOME) {
                    isClimberHomed = false;
                }

                if (DriverStation.isEnabled()) {
                    if (climbIOInputs.velocity.isNear(RadiansPerSecond.of(0), CLIMBER_ZERO_VELOCITY_THRESHOLD)) {
                        if (Double.isNaN(climberHomeTimestamp)) {
                            climberHomeTimestamp = Timer.getFPGATimestamp();
                            return SystemState.HOMING;
                        } else if (Timer.getFPGATimestamp() - climberHomeTimestamp >= CLIMBER_ZERO_VELOCITY_DURATION) {
                            climberHomeTimestamp = Double.NaN;
                            isClimberHomed = true;
                            tareClimberPosition(CLIMBER_HOME_RESET_POSITION);
                            setWantedState(WantedState.IDLE);
                            return SystemState.IDLING;
                        } else {
                            return SystemState.HOMING;
                        }
                    } else {
                        climberHomeTimestamp = Double.NaN;
                        return SystemState.HOMING;
                    }
                }
            }
            case STOW -> {
                if (isAtPosition(CLIMBER_STOWED_SETPOINT)) {
                    return SystemState.STOWED;
                }

                setpointPosition.mut_replace(CLIMBER_STOWED_SETPOINT);
                setWantedState(WantedState.MOVE_TO_POSITION);
            }
            case MOVE_TO_POSITION -> {
                return SystemState.MOVING_TO_POSITION;
            }
            case WINCH_READY -> {
                if (isAtPosition(CLIMBER_READY_SETPOINT)) {
                    return SystemState.WINCH_READY;
                }

                setpointPosition.mut_replace(CLIMBER_READY_SETPOINT);
                setWantedState(WantedState.MOVE_TO_POSITION);

                /* todo: to complete this i need to sort out:
                    1. what state to be in? moving or readying
                    2. how to transition out of the state like homing does with the timer
                 */
            }
            case MANUAL_CLIMB -> {
                // todo: maybe use controller directly?
//                if (posSupplier.getAsBoolean() && negSupplier.getAsBoolean()) {
//                    climbIO.setOpenLoop(Volts.of(0));
//                } else if (posSupplier.getAsBoolean()) {
//                    climbIO.setOpenLoop(Volts.of(volts.get()));
//                } else if (negSupplier.getAsBoolean()) {
//                    climbIO.setOpenLoop(Volts.of(-volts.get()));
//                } else {
//                    climbIO.setOpenLoop(Volts.of(0));
//                }
            }
            case LOCKED -> {
                return SystemState.LOCKED;
            }
            default -> {
                System.out.printf("Fell through on %s wanted state %s%n", this.getClass().getSimpleName(), wantedState);
                return SystemState.IDLING;
            }
        }
        return SystemState.IDLING;
    }

    private void applyStates() {
        switch (systemState) {
            case HOMING -> climbIO.setOpenLoop(CLIMBER_HOMING_VOLTAGE);
            case MOVING_TO_POSITION -> {
                climbIO.setClosedLoop(setpointPosition);
            }
            default -> {
                System.out.printf("Fell through on %s system state %s%n", this.getClass().getSimpleName(), systemState);
                climbIO.setOpenLoop(Volts.of(0));
            }
        }
    }

    @Override
    public void periodic() {
        this.systemState = handleStateTransitions();
        applyStates();
        this.previousWantedState = wantedState;

        climbIO.updateInputs(climbIOInputs);
        Logger.processInputs("Climber", climbIOInputs);
        climbIO.syncControlConstants();
    }

    private void tareClimberPosition(double position) {

    }

    private boolean isAtPosition(Angle position) {
        return position.isNear(
            climbIOInputs.position,
            CLIMBER_SETPOINT_TOLERANCE
        );
    }
}
