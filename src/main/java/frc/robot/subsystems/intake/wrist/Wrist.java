package frc.robot.subsystems.intake.wrist;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants;
import frc.robot.Constants.RobotMode;
import frc.robot.util.MotorAnalysis;
import lombok.Getter;
import lombok.Setter;
import org.littletonrobotics.junction.Logger;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.intake.IntakeConstants.WristConstants.*;

public class Wrist extends SubsystemBase {
    public enum WantedState {
        IDLE,
        STOW,
        DEPLOY,
        HOME,
        SYS_ID
    }

    private enum SystemState {
        IDLING,
        STOWING,
        DEPLOYING,
        HOMING,
        BROKEN,
        SYS_ID
    }

    @Setter
    private WantedState wantedState = WantedState.IDLE;
    private WantedState previousWantedState = WantedState.IDLE;
    private SystemState systemState = SystemState.IDLING;

    private double wristHomeTimestamp = Double.NaN;
    private boolean isWristHomed = false;

    @Getter
    private final SysIdRoutine sysIdRoutine;

    private final WristIO wristIO;
    private final WristIOInputsAutoLogged wristIOInputs = new WristIOInputsAutoLogged();

    public Wrist(WristIO wristIO) {
        this.wristIO = wristIO;
        this.sysIdRoutine = new SysIdRoutine(
            new SysIdRoutine.Config(),
            new SysIdRoutine.Mechanism(wristIO::setOpenLoop, null, this)
        );
    }

    private SystemState handleStateTransitions() {
        if (systemState == SystemState.BROKEN && !MotorAnalysis.reset()) return SystemState.BROKEN;

        if (MotorAnalysis.check("Intake/Wrist")) return SystemState.BROKEN;

        if (!isWristHomed && wantedState != WantedState.HOME) {
            wristHomeTimestamp = Double.NaN;
            return SystemState.IDLING;
        }

        switch (wantedState) {
            case STOW -> {
                return SystemState.STOWING;
            }
            case DEPLOY -> {
                return SystemState.DEPLOYING;
            }
            case HOME -> {
                if (previousWantedState != WantedState.HOME) {
                    isWristHomed = false;
                }

                if (!DriverStation.isDisabled()) {
                    if (Constants.currentMode == RobotMode.SIM) {
                        if (Double.isNaN(wristHomeTimestamp)) wristHomeTimestamp = Timer.getFPGATimestamp();
                        else if (Seconds.of(Timer.getFPGATimestamp() - wristHomeTimestamp).gte(Seconds.of(2))) {
                            wristHomeTimestamp = Double.NaN;
                            isWristHomed = true;
                            tareWristPosition(WRIST_HOME_RESET_POSITION);
                            setWantedState(WantedState.IDLE);
                        }
                        return SystemState.HOMING;
                    }

                    if (wristIOInputs.velocity.isNear(RadiansPerSecond.of(0), WRIST_ZERO_VELOCITY_THRESHOLD)) {
                        if (Double.isNaN(wristHomeTimestamp)) {
                            wristHomeTimestamp = Timer.getFPGATimestamp();
                        } else if (Seconds.of(Timer.getFPGATimestamp() - wristHomeTimestamp).gte(WRIST_ZERO_VELOCITY_DURATION)) {
                            wristHomeTimestamp = Double.NaN;
                            isWristHomed = true;
                            tareWristPosition(WRIST_HOME_RESET_POSITION);
                            setWantedState(WantedState.IDLE);
                            return SystemState.IDLING;
                        }
                    } else {
                        wristHomeTimestamp = Double.NaN;
                    }
                }

                return SystemState.HOMING;
            }
            case SYS_ID -> {
                return SystemState.SYS_ID;
            }
            default -> {
                System.out.printf("Fell through on %s wanted state %s%n", this.getClass().getSimpleName(), wantedState);
                return SystemState.IDLING;
            }
        }
    }

    private void applyStates() {
        switch (systemState) {
            case STOWING -> moveToPosition(WRIST_STOWED_SETPOINT);

            case DEPLOYING -> moveToPosition(WRIST_DEPLOYED_SETPOINT);

            case HOMING -> wristIO.setOpenLoop(WRIST_HOMING_VOLTAGE);

            case SYS_ID -> {}

            default -> {
                System.out.printf("Fell through on %s system state %s%n", this.getClass().getSimpleName(), systemState);
                wristIO.setOpenLoop(Volts.of(0));
            }
        }
    }

    public void periodic() {
        this.systemState = handleStateTransitions();
        applyStates();
        this.previousWantedState = wantedState;

        Logger.recordOutput("Intake/Wrist/WantedState", wantedState);
        Logger.recordOutput("Intake/Wrist/SystemState", systemState);

        wristIO.updateInputs(wristIOInputs);
        Logger.processInputs("Intake/Wrist", wristIOInputs);
        wristIO.syncControlConstants();
    }

    public boolean hasHomeCompleted() {
        return isWristHomed;
    }

    public boolean hasWristDeployed() {
        return isAtAngle(WRIST_DEPLOYED_SETPOINT);
    }

    private void moveToPosition(Angle angle) {
        wristIO.setClosedLoop(new Rotation2d(angle));
    }

    private void tareWristPosition(Angle position) {
        wristIO.resetPosition(position);
    }

    private boolean isAtAngle(Angle angle) {
        return angle.isNear(
            wristIOInputs.position.getMeasure(),
            WRIST_SETPOINT_TOLERANCE
        );
    }
}
