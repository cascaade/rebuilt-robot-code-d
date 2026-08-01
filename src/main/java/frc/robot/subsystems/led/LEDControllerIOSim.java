package frc.robot.subsystems.led;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import org.littletonrobotics.junction.Logger;

import static frc.robot.subsystems.led.LEDConstants.BUFFER_LENGTH;

public class LEDControllerIOSim implements LEDControllerIO {
    private final String[] buffer;
    private LEDAnimation animation;

    public LEDControllerIOSim() {
        this.buffer = new String[BUFFER_LENGTH];

        for (int i = 0; i < buffer.length; i++) {
            buffer[i] = "#000000";
        }
    }

    @Override
    public void clearAnimation() {
        animation = null;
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
    }

    @Override
    public void setLEDs(int r, int g, int b) {
        for (int i = 0; i < buffer.length; i++)
            buffer[i] = String.format("#%02X%02X%02X", r, g, b);
        updateNTBuffer();
    }

    private void updateNTBuffer() {
        for (int i = 0; i < buffer.length; i++)
            Logger.recordOutput("lights/split/" + i, buffer[i]);
        Logger.recordOutput("lights/buffer", buffer);
    }

    /**
     * Helper to compute an interpolated color along a multi-color gradient.
     *
     * @param t Position along the gradient (0.0 to 1.0)
     * @param colors The array of RGB colors to blend
     * @param continuous If true, the gradient blends from the last color back into the first.
     *                   If false, it starts exactly at the first color and ends at the last.
     */
    private int[] getGradientColor(double t, int[][] colors, boolean continuous) {
        if (colors == null || colors.length == 0) return new int[]{0, 0, 0};
        if (colors.length == 1) return colors[0];

        if (continuous) {
            t = t % 1.0;
            if (t < 0) t += 1.0;
        } else {
            t = Math.max(0.0, Math.min(1.0, t));
            if (t == 1.0) return colors[colors.length - 1]; // Hard clamp end
        }

        int segments = continuous ? colors.length : colors.length - 1;
        double scaledTime = t * segments;

        int index1 = (int) Math.floor(scaledTime);
        int index2 = (index1 + 1) % colors.length;
        double fraction = scaledTime - index1;

        int r = (int) Math.round(colors[index1][0] + (colors[index2][0] - colors[index1][0]) * fraction);
        int g = (int) Math.round(colors[index1][1] + (colors[index2][1] - colors[index1][1]) * fraction);
        int b = (int) Math.round(colors[index1][2] + (colors[index2][2] - colors[index1][2]) * fraction);

        return new int[]{r, g, b};
    }

    @Override
    public void update() {
        if (animation == null) return;

        double time = Timer.getFPGATimestamp();
        int animationBufferLength = animation.endIndex() - animation.startIndex();

        switch (animation.animationType()) {
            case BLINK -> {
                double alpha = (time * animation.frameRate()) % 1.0;
                if (alpha < 0) alpha += 1.0;
                boolean isOn = alpha < 0.5;

                for (int i = 0; i < animationBufferLength; i++) {
                    if (isOn) {
                        double t = (double) i / animationBufferLength;
                        int[] color = getGradientColor(t, animation.colors(), true);
                        buffer[animation.startIndex() + i] = String.format("#%02X%02X%02X", color[0], color[1], color[2]);
                    } else {
                        buffer[animation.startIndex() + i] = "#000000";
                    }
                }
            }
            case FLOW -> {
                double alpha = (time * animation.frameRate()) % 1.0;
                if (alpha < 0) alpha += 1.0;

                double fillFraction;
                boolean rev;

                if (alpha < 0.5) {
                    fillFraction = alpha * 2.0;
                    rev = false;
                } else {
                    fillFraction = (1.0 - alpha) * 2.0;
                    rev = true;
                }

                int filledCount = (int) Math.round(fillFraction * animationBufferLength);

                for (int i = 0; i < animationBufferLength; i++) {
                    int j = rev ? animationBufferLength - i - 1 : i;

                    if (i < filledCount) {
                        // The flow acts as a mask over a stationary, non-continuous gradient
                        double t = animationBufferLength > 1 ? (double) j / (animationBufferLength - 1) : 0.0;
                        int[] color = getGradientColor(t, animation.colors(), false);
                        buffer[animation.startIndex() + j] = String.format("#%02X%02X%02X", color[0], color[1], color[2]);
                    } else {
                        buffer[animation.startIndex() + j] = "#000000";
                    }
                }
            }
            case LARSON -> {
                double position = getProgress();

                int trailLength = 4;

                // Larson only uses the first color
                int r = animation.colors()[0][0];
                int g = animation.colors()[0][1];
                int b = animation.colors()[0][2];

                for (int i = 0; i < animationBufferLength; i++) {
                    double distance = Math.abs(i - position);

                    if (distance > trailLength) {
                        buffer[animation.startIndex() + i] = "#000000";
                        continue;
                    }

                    double brightness = Math.pow(
                        Math.max(0.0, 1.0 - distance / (double) (trailLength + 1)),
                        1.8
                    );

                    int scaledR = (int) Math.round(r * brightness);
                    int scaledG = (int) Math.round(g * brightness);
                    int scaledB = (int) Math.round(b * brightness);

                    buffer[animation.startIndex() + i] = String.format(
                        "#%02X%02X%02X",
                        scaledR,
                        scaledG,
                        scaledB
                    );
                }
            }
            case ROTATION -> {
                // Shift continuous gradient based on time
                double offset = time * animation.frameRate();

                for (int i = 0; i < animationBufferLength; i++) {
                    // Minus offset so a positive frame rate slides the gradient visually "forward"
                    double t = ((double) i / animationBufferLength) - offset;

                    int[] color = getGradientColor(t, animation.colors(), true);
                    buffer[animation.startIndex() + i] = String.format("#%02X%02X%02X", color[0], color[1], color[2]);
                }
            }
            default -> {
                for (int i = 0; i < animationBufferLength; i++) {
                    buffer[animation.startIndex() + i] = "#000000";
                }
            }
        }

        updateNTBuffer();
    }

    private boolean shouldReverse() {
        return MathUtil.inputModulus((Timer.getFPGATimestamp() * animation.frameRate()), 0, 1) < 0.5;
    }

    private double getProgress() {
        var o = 3; // larger reduces the ceiling of the range of leds; important to stop leds from "wrapping" at ceiling edge
        var reverse = shouldReverse();
        var through =  MathUtil.inputModulus((Timer.getFPGATimestamp() * animation.frameRate()) * 2, 0, 1);
        return reverse ? (BUFFER_LENGTH - o + 1) - through * (BUFFER_LENGTH - o) : through * (BUFFER_LENGTH - o); // o + 1 gets rid of "pausing" at edges
    }
}
