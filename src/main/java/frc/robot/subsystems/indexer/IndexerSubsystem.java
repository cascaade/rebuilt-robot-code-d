package frc.robot.subsystems.indexer;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.util.TimedCondition;
import lombok.Getter;
import lombok.Setter;
import org.littletonrobotics.junction.Logger;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.indexer.IndexerConstants.ConveyorConstants.CONVEYOR_FEED_SPEED;
import static frc.robot.subsystems.indexer.IndexerConstants.ConveyorConstants.CONVEYOR_REVERSE_SPEED;
import static frc.robot.subsystems.indexer.IndexerConstants.KickerConstants.*;

public class IndexerSubsystem extends SubsystemBase {
    public enum WantedState {
        IDLE,
        FEED,
        REVERSE,
        SYS_ID
    }

    private enum SystemState {
        IDLING,
        FEEDING,
        REVERSING,
        SYS_ID,
        JAMMED
    }

    @Setter
    private WantedState wantedState = WantedState.IDLE;
    private WantedState previousWantedState = WantedState.IDLE;
    private SystemState systemState = SystemState.IDLING;

    @Getter private final SysIdRoutine conveyorSysIdRoutine;
    @Getter private final SysIdRoutine kickerSysIdRoutine;

    private final TimedCondition jamDetector = new TimedCondition(KICKER_JAM_DURATION);

    private final ConveyorIO conveyorIO;
    private final KickerIO kickerIO;
    private final ConveyorIOInputsAutoLogged conveyorIOInputs = new ConveyorIOInputsAutoLogged();
    private final KickerIOInputsAutoLogged kickerIOInputs = new KickerIOInputsAutoLogged();

    public IndexerSubsystem(ConveyorIO conveyorIO, KickerIO kickerIO) {
        this.conveyorIO = conveyorIO;
        this.kickerIO = kickerIO;
        this.conveyorSysIdRoutine = new SysIdRoutine(
            new SysIdRoutine.Config(),
            new SysIdRoutine.Mechanism(conveyorIO::setOpenLoop, null, this)
        );
        this.kickerSysIdRoutine = new SysIdRoutine(
            new SysIdRoutine.Config(),
            new SysIdRoutine.Mechanism(kickerIO::setOpenLoop, null, this)
        );
    }

    private SystemState handleStateTransitions() {
        boolean jammed =
            switch (wantedState) {
                case FEED, REVERSE -> jamDetector.update(
                    kickerIOInputs.velocity.isNear(RadiansPerSecond.of(0), KICKER_JAM_THRESHOLD)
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
            case FEED -> {
                return SystemState.FEEDING;
            }
            case REVERSE -> {
                return SystemState.REVERSING;
            }
            case SYS_ID -> {
                return SystemState.SYS_ID;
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
            case FEEDING -> {
                conveyorIO.setClosedLoop(CONVEYOR_FEED_SPEED);
                kickerIO.setClosedLoop(KICKER_FEED_SPEED);
                return;
            }

            case REVERSING -> {
                conveyorIO.setClosedLoop(CONVEYOR_REVERSE_SPEED);
                kickerIO.setClosedLoop(KICKER_REVERSE_SPEED);
                return;
            }

            case SYS_ID, IDLING, JAMMED -> {
                return;
            }
        }

        System.out.printf("Fell through on %s system state %s%n", this.getClass().getSimpleName(), systemState);
        conveyorIO.setOpenLoop(Volts.of(0));
        kickerIO.setOpenLoop(Volts.of(0));
    }

    public void periodic() {
        this.systemState = handleStateTransitions();
        applyStates();
        this.previousWantedState = wantedState;

        Logger.recordOutput("Indexer/WantedState", wantedState);
        Logger.recordOutput("Indexer/SystemState", systemState);

        conveyorIO.updateInputs(conveyorIOInputs);
        kickerIO.updateInputs(kickerIOInputs);
        Logger.processInputs("Indexer/Conveyor", conveyorIOInputs);
        Logger.processInputs("Indexer/Kicker", kickerIOInputs);
        conveyorIO.syncControlConstants();
        kickerIO.syncControlConstants();
    }
}
