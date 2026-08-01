package frc.robot.subsystems;

import choreo.trajectory.SwerveSample;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotState;
import frc.robot.subsystems.indexer.IndexerSubsystem;
import frc.robot.subsystems.intake.IntakeSubsystem;
import frc.robot.subsystems.led.LEDSubsystem;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import frc.robot.subsystems.swerve.SwerveSubsystem;
import lombok.Setter;
import org.littletonrobotics.junction.Logger;

public class Superstructure extends SubsystemBase {
    public enum WantedSuperState {
        DISABLED,
        HOME,
        DRIVE,
        INTAKE,
        SHOOT,
        PROTECTED,
        SYS_ID
    }

    public enum CurrentSuperState {
        DISABLED,
        HOMING,
        DRIVE,
        INTAKE,
        AIMING_HUB,
        SHOOTING,
        PROTECTED,
        SYS_ID
    }

    @Setter
    private WantedSuperState wantedSuperState = WantedSuperState.DISABLED;
    private WantedSuperState previousWantedSuperState = WantedSuperState.DISABLED;
    private CurrentSuperState currentSuperState = CurrentSuperState.DISABLED;

    private boolean homeCompleted = false;
    private SwerveSample requestedSwerveSample = null;

    private final SwerveSubsystem swerveSubsystem;
    private final IntakeSubsystem intakeSubsystem;
    private final IndexerSubsystem indexerSubsystem;
    private final ShooterSubsystem shooterSubsystem;
    private final LEDSubsystem ledSubsystem;

    public Superstructure(
        SwerveSubsystem swerveSubsystem,
        IntakeSubsystem intakeSubsystem,
        IndexerSubsystem indexerSubsystem,
        ShooterSubsystem shooterSubsystem,
        LEDSubsystem ledSubsystem
    ) {
        this.swerveSubsystem = swerveSubsystem;
        this.intakeSubsystem = intakeSubsystem;
        this.indexerSubsystem = indexerSubsystem;
        this.shooterSubsystem = shooterSubsystem;
        this.ledSubsystem = ledSubsystem;
    }

    private CurrentSuperState handleStateTransitions() {
        if (DriverStation.isDisabled() || !DriverStation.isJoystickConnected(0)) {
            return CurrentSuperState.DISABLED;
        }

        if (!homeCompleted) {
            this.wantedSuperState = WantedSuperState.HOME;
        }

        switch (wantedSuperState) {
            case DRIVE -> {
                return CurrentSuperState.DRIVE;
            }
            case INTAKE -> {
                return CurrentSuperState.INTAKE;
            }
            case SHOOT -> {
                if (shooterSubsystem.isAtSpeed() && swerveSubsystem.isAligned() || RobotState.getInstance().isOutsideAllianceZone()) {
                    return CurrentSuperState.SHOOTING;
                } else {
                    return CurrentSuperState.AIMING_HUB;
                }
            }
            case PROTECTED -> {
                return CurrentSuperState.PROTECTED;
            }
            case HOME -> {
                if (previousWantedSuperState != WantedSuperState.HOME) {
                    homeCompleted = false;
                }

                if (!hasHomeCompleted()) {
                    return CurrentSuperState.HOMING;
                }
                homeCompleted = true;
                setWantedSuperState(WantedSuperState.DRIVE);
                return CurrentSuperState.DRIVE;
            }
            case SYS_ID -> {
                return CurrentSuperState.SYS_ID;
            }
        }

        System.out.printf("Fell through on %s wanted state %s%n", this.getClass().getSimpleName(), wantedSuperState);
        return CurrentSuperState.DRIVE;
    }

    private void applyStates() {
        ShooterSubsystem.WantedState shooterState = RobotState.getInstance().isOutsideAllianceZone() ? ShooterSubsystem.WantedState.PASS : ShooterSubsystem.WantedState.RESPONSIVE;
        LEDSubsystem.WantedState ledState = LEDSubsystem.WantedState.DISPLAY_OFF;

        swerveSubsystem.requestFollowTrajectory(requestedSwerveSample);

        switch (currentSuperState) {
            case DRIVE -> {
                if (DriverStation.isAutonomousEnabled()) {
                    swerveSubsystem.setWantedState(SwerveSubsystem.WantedState.TRAJECTORY);
                    ledSubsystem.setWantedState(LEDSubsystem.WantedState.AUTONOMOUS);
                    shooterState = ShooterSubsystem.WantedState.RESPONSIVE;
                } else {
                    swerveSubsystem.setWantedState(SwerveSubsystem.WantedState.TELEOP);
                    ledSubsystem.setWantedState(LEDSubsystem.WantedState.TELEOP);
                }

                intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.IDLE);
                indexerSubsystem.setWantedState(IndexerSubsystem.WantedState.IDLE);
                shooterSubsystem.setWantedState(shooterState);
                ledSubsystem.setWantedState(ledState);
                return;
            }
            case INTAKE -> {
                if (DriverStation.isAutonomousEnabled()) {
                    swerveSubsystem.setWantedState(SwerveSubsystem.WantedState.TRAJECTORY);
                } else {
                    swerveSubsystem.setWantedState(SwerveSubsystem.WantedState.TELEOP);
                }

                intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.INTAKE);
                indexerSubsystem.setWantedState(IndexerSubsystem.WantedState.REVERSE);
                shooterSubsystem.setWantedState(shooterState);
                ledSubsystem.setWantedState(LEDSubsystem.WantedState.INTAKING);
                return;
            }
            case AIMING_HUB -> {
                swerveSubsystem.setWantedState(SwerveSubsystem.WantedState.AIM_HUB);
                intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.IDLE);
                indexerSubsystem.setWantedState(IndexerSubsystem.WantedState.IDLE);
                shooterSubsystem.setWantedState(shooterState);
                ledSubsystem.setWantedState(LEDSubsystem.WantedState.AIMING_HUB);
                return;
            }
            case SHOOTING -> {
                if (RobotState.getInstance().isOutsideAllianceZone()) {
                    swerveSubsystem.setWantedState(SwerveSubsystem.WantedState.AIM_PASS);
                    intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.INTAKE);
                    ledState = LEDSubsystem.WantedState.PASSING;
                } else {
                    swerveSubsystem.setWantedState(SwerveSubsystem.WantedState.CROSS);
                    intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.PULSE);
                    ledState = LEDSubsystem.WantedState.SHOOT;
                }

                indexerSubsystem.setWantedState(IndexerSubsystem.WantedState.FEED);
                shooterSubsystem.setWantedState(shooterState);
                ledSubsystem.setWantedState(ledState);
                return;
            }
            case PROTECTED -> {
                swerveSubsystem.setWantedState(SwerveSubsystem.WantedState.CROSS);
                intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.IDLE);
                indexerSubsystem.setWantedState(IndexerSubsystem.WantedState.IDLE);
                return;
            }
            case HOMING -> {
                swerveSubsystem.setWantedState(SwerveSubsystem.WantedState.STOP);
                intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.HOME);
                indexerSubsystem.setWantedState(IndexerSubsystem.WantedState.IDLE);
                shooterState = ShooterSubsystem.WantedState.IDLE;
                ledState = LEDSubsystem.WantedState.HOMING;
                shooterSubsystem.setWantedState(shooterState);
                ledSubsystem.setWantedState(ledState);
                return;
            }
            case DISABLED -> {
                requestedSwerveSample = null;

                if (Timer.getFPGATimestamp() < 15) {
                    ledState = LEDSubsystem.WantedState.BOOT;
                } else if (DriverStation.isDSAttached()) {
                    ledState = LEDSubsystem.WantedState.DISABLED;
                } else {
                    ledState = LEDSubsystem.WantedState.DISCONNECTED;
                }

                swerveSubsystem.setWantedState(SwerveSubsystem.WantedState.STOP);
                intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.IDLE);
                indexerSubsystem.setWantedState(IndexerSubsystem.WantedState.IDLE);
                shooterSubsystem.setWantedState(ShooterSubsystem.WantedState.IDLE);
                ledSubsystem.setWantedState(ledState);
                return;
            }
            case SYS_ID -> {
                swerveSubsystem.setWantedState(SwerveSubsystem.WantedState.SYS_ID);
                intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.SYS_ID);
                indexerSubsystem.setWantedState(IndexerSubsystem.WantedState.SYS_ID);
                shooterSubsystem.setWantedState(ShooterSubsystem.WantedState.SYS_ID);
                ledSubsystem.setWantedState(LEDSubsystem.WantedState.SYS_ID);
                return;
            }
        }

        System.out.printf("Fell through on %s system state %s%n", this.getClass().getSimpleName(), currentSuperState);
        swerveSubsystem.setWantedState(SwerveSubsystem.WantedState.STOP);
        intakeSubsystem.setWantedState(IntakeSubsystem.WantedState.IDLE);
        indexerSubsystem.setWantedState(IndexerSubsystem.WantedState.IDLE);
        shooterSubsystem.setWantedState(ShooterSubsystem.WantedState.IDLE);
        ledSubsystem.setWantedState(LEDSubsystem.WantedState.ERROR);
    }

    @Override
    public void periodic() {
        this.currentSuperState = handleStateTransitions();
        applyStates();
        this.previousWantedSuperState = wantedSuperState;

        Logger.recordOutput("Superstructure/WantedSuperState", wantedSuperState);
        Logger.recordOutput("Superstructure/CurrentSuperState", currentSuperState);
    }

    public boolean hasHomeCompleted() {
        return intakeSubsystem.hasHomeCompleted();
    }

    public Command intakeCommand() {
        return this.startEnd(
            () -> setWantedSuperState(WantedSuperState.INTAKE),
            () -> setWantedSuperState(WantedSuperState.DRIVE)
        ).withName("SuperstructureIntake");
    }

    public Command shootCommand() {
        return this.startEnd(
            () -> setWantedSuperState(WantedSuperState.SHOOT),
            () -> setWantedSuperState(WantedSuperState.DRIVE)
        ).withName("SuperstructureShoot");
    }

    public Command disableCommand() {
        return runOnce(
            () -> setWantedSuperState(WantedSuperState.DISABLED)
        );
    }

    public void requestFollowTrajectory(SwerveSample sample) {
        requestedSwerveSample = sample;
    }
}
