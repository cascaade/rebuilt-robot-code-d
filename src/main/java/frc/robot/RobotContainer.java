// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj2.command.*;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.Constants.OperatorConstants;
import frc.robot.Constants.RobotMode;
import frc.robot.autos.AutoBrain;
import frc.robot.subsystems.Superstructure;
import frc.robot.subsystems.Superstructure.WantedSuperState;
import frc.robot.subsystems.indexer.*;
import frc.robot.subsystems.intake.IntakeConstants.RollerConstants;
import frc.robot.subsystems.intake.IntakeConstants.WristConstants;
import frc.robot.subsystems.intake.IntakeSubsystem;
import frc.robot.subsystems.intake.rollers.RollersIO;
import frc.robot.subsystems.intake.rollers.RollersIOSpark;
import frc.robot.subsystems.intake.wrist.WristIO;
import frc.robot.subsystems.intake.wrist.WristIOSpark;
import frc.robot.subsystems.led.LEDControllerIOSim;
import frc.robot.subsystems.led.LEDSubsystem;
import frc.robot.subsystems.shooter.*;
import frc.robot.subsystems.swerve.*;
import frc.robot.subsystems.vision.*;

public class RobotContainer {
    private final CommandXboxController controller;

    private final SwerveSubsystem swerveSubsystem;
    private final ShooterSubsystem shooterSubsystem;
    private final IndexerSubsystem indexerSubsystem;
    private final IntakeSubsystem intakeSubsystem;
    private final LEDSubsystem ledSubsystem;
    private final VisionSubsystem visionSubsystem;

    private final AutoBrain autoBrain;

    private final Superstructure superstructure;

    // todo: research on why this can't be anywhere but here (tried in constructor, first thing, no work)
    private final RobotState robotState = RobotState.getInstance();

    public RobotContainer() {
        Preferences.removeAll();

        controller = new CommandXboxController(OperatorConstants.OPERATOR_CONTROLLER_PORT);

        switch (Constants.currentMode) {
            case REAL:
                swerveSubsystem = new SwerveSubsystem(
                    controller,
                    new GyroIOPigeon(),
                    new SDSModuleIOSpark(0),
                    new SDSModuleIOSpark(1),
                    new SDSModuleIOSpark(2),
                    new SDSModuleIOSpark(3)
                );
                shooterSubsystem = new ShooterSubsystem(
                    new ShooterIOTalon(ShooterConstants.shooterLMotorCANID),
                    new ShooterIOTalon(ShooterConstants.shooterMMotorCANID),
                    new ShooterIOTalon(ShooterConstants.shooterRMotorCANID),
                    swerveSubsystem::getPose
                );
                indexerSubsystem = new IndexerSubsystem(
                    new ConveyorIOSpark(ShooterConstants.feederMotorCANID),
                    new KickerIOSpark(ShooterConstants.indexMotorCANID)
                );
                intakeSubsystem = new IntakeSubsystem(
                    new WristIOSpark(WristConstants.WRIST_CAN_ID),
                    new RollersIOSpark(RollerConstants.ROLLERS_CAN_ID)
                );
                visionSubsystem = new VisionSubsystem(
                    swerveSubsystem::addVisionMeasurement,
                    new VisionIOPhoton(VisionConstants.camConfigs[0]),
                    new VisionIOPhoton(VisionConstants.camConfigs[1]),
                    new VisionIOPhoton(VisionConstants.camConfigs[2]),
                    new VisionIOPhoton(VisionConstants.camConfigs[3])
                );
                break;
            case SIM:
                swerveSubsystem = new SwerveSubsystem(
                    controller,
                    new GyroIO() {
                    },
                    new SDSModuleIOSim(),
                    new SDSModuleIOSim(),
                    new SDSModuleIOSim(),
                    new SDSModuleIOSim()
                );
                visionSubsystem = new VisionSubsystem(
                    swerveSubsystem::addVisionMeasurement,
                    new VisionIO() {
                    },
                    new VisionIO() {
                    },
                    new VisionIO() {
                    },
                    new VisionIO() {
                    }
                );
                shooterSubsystem = new ShooterSubsystem(
                    new ShooterIOSim(),
                    new ShooterIOSim(),
                    new ShooterIOSim(),
                    swerveSubsystem::getPose
                );
                indexerSubsystem = new IndexerSubsystem(
                    new ConveyorIO() {
                    },
                    new KickerIO() {
                    }
                );
                intakeSubsystem = new IntakeSubsystem(
                    new WristIO() {
                    },
                    new RollersIO() {
                    }
                );
                break;
            default:
                swerveSubsystem = new SwerveSubsystem(
                    controller,
                    new GyroIO() {
                    },
                    new SDSModuleIO() {
                    },
                    new SDSModuleIO() {
                    },
                    new SDSModuleIO() {
                    },
                    new SDSModuleIO() {
                    }
                );
                visionSubsystem = new VisionSubsystem(
                    swerveSubsystem::addVisionMeasurement,
                    new VisionIO() {
                    },
                    new VisionIO() {
                    },
                    new VisionIO() {
                    },
                    new VisionIO() {
                    }
                );
                shooterSubsystem = new ShooterSubsystem(
                    new ShooterIO() {
                    },
                    new ShooterIO() {
                    },
                    new ShooterIO() {
                    },
                    swerveSubsystem::getPose
                );
                indexerSubsystem = new IndexerSubsystem(
                    new ConveyorIO() {
                    },
                    new KickerIO() {
                    }
                );
                intakeSubsystem = new IntakeSubsystem(
                    new WristIO() {
                    },
                    new RollersIO() {
                    }
                );
                break;
        }

        ledSubsystem = new LEDSubsystem(
            new LEDControllerIOSim()
        );

        superstructure = new Superstructure(
            swerveSubsystem,
            intakeSubsystem,
            indexerSubsystem,
            shooterSubsystem,
            ledSubsystem
        );

        if (Constants.currentMode == RobotMode.SYS_ID)
            superstructure.setWantedSuperState(WantedSuperState.SYS_ID);

        configureBindings();

        autoBrain = new AutoBrain(superstructure, swerveSubsystem);
    }

    private void configureBindings() {
        if (Constants.currentMode == RobotMode.REAL || Constants.currentMode == RobotMode.SIM) {
            controller.leftBumper().or(controller.x()).whileTrue(superstructure.intakeCommand());
            controller.rightTrigger().or(controller.y()).whileTrue(superstructure.shootCommand());
        } else if (Constants.currentMode == RobotMode.SYS_ID) {
            var leftBumper = controller.leftBumper();
            var rightBumper = controller.rightBumper();
            var leftTrigger = controller.leftTrigger();

            // no meta key | Swerve
            var noMeta = leftBumper.negate().and(rightBumper.negate()).and(leftTrigger.negate());
            noMeta.and(controller.a()).whileTrue(swerveSubsystem.getDriveSysIdRoutine().dynamic(Direction.kForward));
            noMeta.and(controller.b()).whileTrue(swerveSubsystem.getDriveSysIdRoutine().dynamic(Direction.kReverse));
            noMeta.and(controller.x()).whileTrue(swerveSubsystem.getDriveSysIdRoutine().quasistatic(Direction.kForward));
            noMeta.and(controller.y()).whileTrue(swerveSubsystem.getDriveSysIdRoutine().quasistatic(Direction.kReverse));

            // leftBumper meta key | Intake (Wrist)
            var leftBumperOnly = leftBumper.and(rightBumper.negate()).and(leftTrigger.negate());
            leftBumperOnly.and(controller.a()).whileTrue(intakeSubsystem.getWrist().getSysIdRoutine().dynamic(Direction.kForward));
            leftBumperOnly.and(controller.b()).whileTrue(intakeSubsystem.getWrist().getSysIdRoutine().dynamic(Direction.kReverse));
            leftBumperOnly.and(controller.x()).whileTrue(intakeSubsystem.getWrist().getSysIdRoutine().quasistatic(Direction.kForward));
            leftBumperOnly.and(controller.y()).whileTrue(intakeSubsystem.getWrist().getSysIdRoutine().quasistatic(Direction.kReverse));

            // rightBumper meta key | Intake (Rollers)
            var rightBumperOnly = rightBumper.and(leftBumper.negate()).and(leftTrigger.negate());
            rightBumperOnly.and(controller.a()).whileTrue(intakeSubsystem.getRollers().getSysIdRoutine().dynamic(Direction.kForward));
            rightBumperOnly.and(controller.b()).whileTrue(intakeSubsystem.getRollers().getSysIdRoutine().dynamic(Direction.kReverse));
            rightBumperOnly.and(controller.x()).whileTrue(intakeSubsystem.getRollers().getSysIdRoutine().quasistatic(Direction.kForward));
            rightBumperOnly.and(controller.y()).whileTrue(intakeSubsystem.getRollers().getSysIdRoutine().quasistatic(Direction.kReverse));

            // leftTrigger meta key | Indexer (Conveyor)
            var leftTriggerOnly = leftTrigger.and(leftBumper.negate()).and(rightBumper.negate());
            leftTriggerOnly.and(controller.a()).whileTrue(indexerSubsystem.getConveyorSysIdRoutine().dynamic(Direction.kForward));
            leftTriggerOnly.and(controller.b()).whileTrue(indexerSubsystem.getConveyorSysIdRoutine().dynamic(Direction.kReverse));
            leftTriggerOnly.and(controller.x()).whileTrue(indexerSubsystem.getConveyorSysIdRoutine().quasistatic(Direction.kForward));
            leftTriggerOnly.and(controller.y()).whileTrue(indexerSubsystem.getConveyorSysIdRoutine().quasistatic(Direction.kReverse));

            // leftTrigger AND meta key | Indexer (Kicker)
            var leftTriggerAndLeftBumper = leftTrigger.and(leftBumper).and(rightBumper.negate());
            leftTriggerAndLeftBumper.and(controller.a()).whileTrue(indexerSubsystem.getKickerSysIdRoutine().dynamic(Direction.kForward));
            leftTriggerAndLeftBumper.and(controller.b()).whileTrue(indexerSubsystem.getKickerSysIdRoutine().dynamic(Direction.kReverse));
            leftTriggerAndLeftBumper.and(controller.x()).whileTrue(indexerSubsystem.getKickerSysIdRoutine().quasistatic(Direction.kForward));
            leftTriggerAndLeftBumper.and(controller.y()).whileTrue(indexerSubsystem.getKickerSysIdRoutine().quasistatic(Direction.kReverse));

            // rightBumper AND leftBumper meta keys | Shooter
            var leftBumperAndRightBumper = leftBumper.and(rightBumper).and(leftTrigger.negate());
            leftBumperAndRightBumper.and(controller.a()).whileTrue(shooterSubsystem.getSysIdRoutine().dynamic(Direction.kForward));
            leftBumperAndRightBumper.and(controller.b()).whileTrue(shooterSubsystem.getSysIdRoutine().dynamic(Direction.kReverse));
            leftBumperAndRightBumper.and(controller.x()).whileTrue(shooterSubsystem.getSysIdRoutine().quasistatic(Direction.kForward));
            leftBumperAndRightBumper.and(controller.y()).whileTrue(shooterSubsystem.getSysIdRoutine().quasistatic(Direction.kReverse));
        }
    }

    public void testPeriodic() {
        swerveSubsystem.periodic();
    }

    public Command getAutonomousCommand() {
        return Commands.runOnce(() -> superstructure.setWantedSuperState(WantedSuperState.DRIVE))
            .andThen(new WaitUntilCommand(superstructure::hasHomeCompleted))
            .andThen(autoBrain.fetchAuto().cmd())
            .andThen(superstructure.disableCommand());
    }
}
