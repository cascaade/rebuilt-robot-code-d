package frc.robot.subsystems.led;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj.LEDPattern.GradientType;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.util.Color;
import frc.robot.subsystems.led.LEDAnimation.LEDAnimationType;

import java.util.Arrays;
import java.util.Map;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.led.LEDConstants.BUFFER_LENGTH;
import static frc.robot.subsystems.led.LEDConstants.LED_SPACING;

public class LEDControllerIOAddressableLED implements LEDControllerIO {
    private final AddressableLED led;
    private final AddressableLEDBuffer buffer;
    private LEDAnimation animation;

    private LEDPattern pattern;

    public LEDControllerIOAddressableLED(int port) {
        led = new AddressableLED(port);
        buffer = new AddressableLEDBuffer(BUFFER_LENGTH);

        pattern = LEDPattern.kOff;

        led.setLength(buffer.getLength());
        led.setData(buffer);
        led.start();
    }

    @Override
    public void clearAnimation() {
        animation = null;
        pattern = LEDPattern.kOff;
    }

    private LEDPattern getBase(int[][] colors, boolean continuous) {
        var cs = Arrays.stream(animation.colors()).map((int[] rgb) -> new Color(rgb[0], rgb[1], rgb[2])).toArray(Color[]::new);

        if (colors.length > 1) {
            return LEDPattern.gradient(
                continuous ? GradientType.kContinuous : GradientType.kDiscontinuous,
                cs
            );
        } else if (colors.length == 1) {
            return LEDPattern.solid(cs[0]);
        }

        return LEDPattern.kOff;
    }

    @Override
    public void setAnimation(LEDAnimation animation) {
        if (
            Math.min(Math.max(animation.startIndex(), 0), BUFFER_LENGTH) == animation.startIndex()
                && Math.min(Math.max(animation.endIndex(), 0), BUFFER_LENGTH) == animation.endIndex()
                && animation.startIndex() < animation.endIndex()
        ) {
            this.animation = animation;
        } else {
            throw new RuntimeException("[LEDs] Tried to set unacceptable animation");
        }

        switch (animation.animationType()) {
            case FLOW -> {
                BooleanSupplier shouldReverse = () -> MathUtil.inputModulus((Timer.getFPGATimestamp() * animation.frameRate()), 0, 2) < 1;
                DoubleSupplier throughSupplier = () -> MathUtil.inputModulus((Timer.getFPGATimestamp() * animation.frameRate()), 0, 1);
                DoubleSupplier progressSupplier = () -> shouldReverse.getAsBoolean() ? 1 - throughSupplier.getAsDouble() : throughSupplier.getAsDouble();

                var mask = LEDPattern.progressMaskLayer(progressSupplier);
                var reverse = shouldReverse.getAsBoolean();

                pattern = getBase(animation.colors(), false)
                    .mask(reverse ? mask.reversed() : mask);
            }
            case ROTATION ->
                pattern = getBase(animation.colors(), true)
                    .scrollAtRelativeSpeed(Value.per(Second).of(animation.frameRate()));
            case LARSON -> {
                var color = Arrays.stream(animation.colors()).map((int[] rgb) -> new Color(rgb[0], rgb[1], rgb[2])).toArray(Color[]::new)[0];
                pattern = LEDPattern.steps(Map.of(
                    0.0, Color.kBlack,
                    1.0/BUFFER_LENGTH, scale(color),
                    2.0/BUFFER_LENGTH, color,
                    3.0/BUFFER_LENGTH, scale(color),
                    4.0/BUFFER_LENGTH, Color.kBlack
                ));
            }
            default ->
                pattern = getBase(animation.colors(), false)
                    .blink(Seconds.of(1 / animation.frameRate()));
        }
    }

    private Color scale(Color c) {
        return new Color(c.red / 10.0, c.green / 10.0, c.blue / 10.0);
    }

    @Override
    public void setLEDs(int r, int g, int b) {
        pattern = LEDPattern.solid(scale(new Color(r, g, b)));
    }

    @Override
    public void update() {
        var tempPattern = pattern;

        if (animation != null) {
            if (animation.animationType() == LEDAnimationType.LARSON) {
                var progress = getProgress();

                tempPattern = pattern.offsetBy((int) progress - 1); // -1 ensures the beam bounces all the way on the start wall
            }
        }

        tempPattern.atBrightness(Value.of(.2)).applyTo(buffer);
        led.setData(buffer);
    }

    private double getProgress() {
        var o = 3; // larger reduces the ceiling of the range of leds; important to stop leds from "wrapping" at ceiling edge
        var reverse = MathUtil.inputModulus((Timer.getFPGATimestamp() * animation.frameRate()), 0, 2) < 1;
        var through =  MathUtil.inputModulus((Timer.getFPGATimestamp() * animation.frameRate()), 0, 1);
        return reverse ? (BUFFER_LENGTH - o + 1) - through * (BUFFER_LENGTH - o) : through * (BUFFER_LENGTH - o); // o + 1 gets rid of "pausing" at edges
    }
}
