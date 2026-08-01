package frc.robot.subsystems.led;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import lombok.Setter;
import org.littletonrobotics.junction.Logger;

import java.util.Arrays;
import java.util.stream.Collectors;

import static frc.robot.subsystems.led.LEDAnimation.LEDAnimationType.*;
import static frc.robot.subsystems.led.LEDConstants.BUFFER_LENGTH;

public class LEDSubsystem extends SubsystemBase {
    public enum WantedState {
        DISPLAY_OFF,
        DISABLED,
        DISCONNECTED,
        AUTONOMOUS,
        TELEOP,
        AIMING_HUB,
        PASSING,
        INTAKING,
        HOMING,
        SHOOT,
        BOOT,
        SYS_ID,
        ERROR
    }

    private enum SystemState {
        DISPLAYING_OFF,
        DISABLED,
        DISCONNECTED,
        AUTONOMOUS,
        TELEOP,
        AIMING_HUB,
        PASSING,
        INTAKING,
        HOMING,
        SHOOT,
        BOOT,
        SYS_ID,
        ERROR
    }

    @Setter
    private WantedState wantedState = WantedState.DISPLAY_OFF;
    private WantedState previousWantedState = WantedState.DISPLAY_OFF;
    private SystemState systemState = SystemState.DISPLAYING_OFF;

    // CHOOSER IS DEBUG ONLY
//    private final SendableChooser<WantedState> chooser;

    private final LEDControllerIO controllerIO;
    private final LEDControllerIOInputsAutoLogged controllerIOInputs;

    public LEDSubsystem(LEDControllerIO controllerIO) {
        this.controllerIO = controllerIO;
        this.controllerIOInputs = new LEDControllerIOInputsAutoLogged();

//        chooser = new SendableChooser<>();

//        for (WantedState state : WantedState.values()) {
//            String name = Arrays.stream(state.name().toLowerCase().split("_"))
//                .map(s -> Character.toUpperCase(s.charAt(0)) + s.substring(1))
//                .collect(Collectors.joining(" "));
//
//            if (state == WantedState.DISPLAY_OFF) {
//                chooser.setDefaultOption(name, state);
//            } else {
//                chooser.addOption(name, state);
//            }
//        }
//
//        SmartDashboard.putData("LED State", chooser);
    }

    public SystemState handleStateTransitions() {
        if (wantedState == WantedState.DISPLAY_OFF) return SystemState.DISPLAYING_OFF;
        return SystemState.valueOf(wantedState.name());
    }

    public void applyStates() {
        switch (systemState) {
            case DISPLAYING_OFF:
                controllerIO.clearAnimation();
                controllerIO.setLEDs(0, 0, 0);
                return;
            case DISABLED:
                controllerIO.clearAnimation();
                controllerIO.setLEDs(255, 0, 0);
                return;
            case DISCONNECTED:
                controllerIO.setAnimation(new LEDAnimation(
                    BLINK,
                    0,
                    BUFFER_LENGTH,
                    0.5,
                    new int[]{255, 0, 0}
                ));
                return;
            case AUTONOMOUS:
                controllerIO.setAnimation(new LEDAnimation(
                    BLINK,
                    0,
                    BUFFER_LENGTH,
                    1.5,
                    new int[]{255, 255, 0}
                ));
                return;
            case TELEOP:
                controllerIO.setAnimation(new LEDAnimation(
                    BLINK,
                    0,
                    BUFFER_LENGTH,
                    1.5,
                    new int[]{0, 255, 0}
                ));
                return;
            case AIMING_HUB:
                controllerIO.setAnimation(new LEDAnimation(
                    LARSON,
                    0,
                    BUFFER_LENGTH,
                    1,
                    new int[]{0, 255, 0}
                ));
                return;
            case INTAKING:
                controllerIO.setAnimation(new LEDAnimation(
                    LARSON,
                    0,
                    BUFFER_LENGTH,
                    1,
                    new int[]{0, 0, 255}
                ));
                return;
            case PASSING:
                controllerIO.setAnimation(new LEDAnimation(
                    FLOW,
                    0,
                    BUFFER_LENGTH,
                    .5,
                    new int[]{255, 0, 255},
                    new int[]{255, 40, 40},
                    new int[]{255, 80, 0}
                ));
                return;
            case HOMING:
                controllerIO.setAnimation(new LEDAnimation(
                    FLOW,
                    0,
                    BUFFER_LENGTH,
                    1,
                    new int[]{255, 255, 255}
                ));
                return;
            case SYS_ID:
                controllerIO.setAnimation(new LEDAnimation(
                    FLOW,
                    0,
                    BUFFER_LENGTH,
                    1,
                    new int[]{255, 80, 0},
                    new int[]{255, 40, 80},
                    new int[]{255, 0, 255}
                ));
                return;
            case ERROR:
                controllerIO.setAnimation(new LEDAnimation(
                    BLINK,
                    0,
                    BUFFER_LENGTH,
                    10,
                    new int[]{255, 0, 0}
                ));
                return;
            case BOOT, SHOOT:
                controllerIO.setAnimation(new LEDAnimation(
                    ROTATION,
                    0,
                    BUFFER_LENGTH,
                    -1,
                    new int[]{0, 0, 255},
                    new int[]{0, 0, 255},
                    new int[]{255, 225, 0},
                    new int[]{255, 225, 0}
                ));
                return;
        }

        System.out.printf("Fell through on %s system state %s%n", this.getClass().getSimpleName(), systemState);
        controllerIO.setLEDs(0, 0, 0);
    }

    @Override
    public void periodic() {
//        setWantedState(chooser.getSelected());

        this.systemState = handleStateTransitions();
        applyStates();
        this.previousWantedState = wantedState;

        Logger.recordOutput("LEDs/WantedState", wantedState);
        Logger.recordOutput("LEDs/SystemState", systemState);

        controllerIO.update();
    }
}
