package botracing.game;

import botracing.drivers.CenterlineDriver;

import java.awt.image.BufferedImage;
import java.util.List;

/** Checks the painted cue ordering on the approach to Harbor Loop's first bend. */
public final class GuideTests {
    private GuideTests() {}

    public static void brakingPreview() {
        Cues distant = paintedCues(35, 6);
        require(distant.green() && distant.amberX() == Integer.MAX_VALUE && distant.redX() == Integer.MAX_VALUE,
                "a slow car with a straight ahead should see green: " + distant);

        Cues slow = paintedCues(140, 18);
        require(slow.green() && slow.amberX() < slow.redX() && slow.redX() != Integer.MAX_VALUE,
                "a slow approach should show green nearby, then amber and red for the bend: " + slow);

        Cues fast = paintedCues(140, 38);
        require(fast.amberX() < slow.amberX() && fast.redX() < slow.redX(),
                "a faster approach should bring both cues closer: slow " + slow + ", fast " + fast);
    }

    private static Cues paintedCues(double distance, double speed) {
        GameApp app = new GameApp(List.of());
        RaceScreen screen = new RaceScreen(app, new GameApp.RaceSetup("harbor-loop", List.of(), 1),
                new CenterlineDriver(), "You");
        var point = screen.race().track().sample(distance);
        BufferedImage image = new BufferedImage(800, 360, BufferedImage.TYPE_INT_ARGB);
        var graphics = image.createGraphics();
        graphics.translate(16, 100);
        graphics.scale(2.5, 2.5);
        screen.paintRacingLine(graphics, speed, point.x(), point.y());
        graphics.dispose();

        boolean green = false;
        int amber = Integer.MAX_VALUE;
        int red = Integer.MAX_VALUE;
        for (int x = 0; x < image.getWidth(); x++) {
            for (int y = 0; y < image.getHeight(); y++) {
                int pixel = image.getRGB(x, y);
                if (pixel >>> 24 == 0) continue;
                int r = pixel >> 16 & 255, g = pixel >> 8 & 255;
                // Compare channels with slack for rounding when the translucent guide is painted.
                if (r < 100 && g > 170) green = true;
                if (r > 200 && g > 170) amber = Math.min(x, amber);
                if (r > 200 && g < 110) red = Math.min(x, red);
            }
        }
        return new Cues(green, amber, red);
    }

    private record Cues(boolean green, int amberX, int redX) {}

    private static void require(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }
}
