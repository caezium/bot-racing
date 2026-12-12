package botracing.game;

import botracing.api.Observation;
import botracing.drivers.DriverRegistry;
import botracing.sim.Car;
import botracing.sim.Race;

import java.awt.event.KeyEvent;
import java.awt.image.BufferedImage;
import java.util.List;

public final class SpectatorTests {
    private SpectatorTests() {}

    public static void followIndividualRivals() {
        var rivals = DriverRegistry.baselines();
        var app = new GameApp(rivals);
        var setup = new GameApp.RaceSetup("harbor-loop", rivals, 1);
        app.startRace(setup);
        var screen = (RaceScreen) app.screen();
        Car player = screen.cameraCar();
        app.keys().set(KeyEvent.VK_UP, true);
        screen.advanceTicks(Race.COUNTDOWN_TICKS + 60);
        require(player.speed() > 0, "player is driving before switching");
        screen.keyPressed(KeyEvent.VK_V);
        require(screen.cameraCar().name().equals(rivals.get(0).displayName()), "first rival is watched");
        double x = player.x(), y = player.y();
        app.keys().set(KeyEvent.VK_UP, true);
        screen.keyPressed(KeyEvent.VK_R);
        screen.advanceTicks(120);
        require(player.speed() == 0 && player.x() == x && player.y() == y, "player stays parked");
        screen.keyPressed(KeyEvent.VK_CLOSE_BRACKET);
        require(screen.cameraCar().name().equals(rivals.get(1).displayName()), "next rival is watched");
        screen.keyPressed(KeyEvent.VK_OPEN_BRACKET);
        require(screen.cameraCar().name().equals(rivals.get(0).displayName()), "previous rival is watched");
        screen.keyPressed(KeyEvent.VK_V);
        require(screen.cameraCar() == player, "camera returns to the player");
        app.keys().set(KeyEvent.VK_UP, true);
        screen.advanceTicks(60);
        require(player.speed() > 0, "player controls work after spectating");

        app.startRace(setup);
        screen = (RaceScreen) app.screen();
        screen.keyPressed(KeyEvent.VK_V);
        screen.advanceTicks(8000);
        require(app.screen() instanceof ResultsScreen, "race ends when the rivals finish");

        app.startRace(new GameApp.RaceSetup("harbor-loop", List.of(), 1));
        screen = (RaceScreen) app.screen();
        player = screen.cameraCar();
        screen.keyPressed(KeyEvent.VK_V);
        require(screen.cameraCar() == player && player.isActive(), "solo race cannot park the only car");
    }

    public static void telemetry() {
        var rivals = DriverRegistry.baselines();
        var app = new GameApp(rivals);
        var setup = new GameApp.RaceSetup("harbor-loop", rivals, 1);
        app.startRace(setup);
        var screen = (RaceScreen) app.screen();
        require(!screen.telemetryVisible(), "telemetry starts hidden");
        screen.keyPressed(KeyEvent.VK_F3);
        require(screen.telemetryVisible(), "F3 enables telemetry");
        app.screenshot(960, 610);
        app.keys().set(KeyEvent.VK_UP, true);
        screen.advanceTicks(Race.COUNTDOWN_TICKS + 30);
        var race = screen.race();
        var slot = race.slot(screen.cameraCar().index());
        var command = slot.lastDecision();
        require(command.throttle == 1, "panel reports the player's command");
        app.keys().clear();
        screen.stepOnce();
        require(screen.cameraCar().applied() == command && slot.lastDecision().throttle == 0,
                "telemetry distinguishes decisions from applied inputs");
        screen.keyPressed(KeyEvent.VK_V);
        screen.keyPressed(KeyEvent.VK_CLOSE_BRACKET);
        screen.stepOnce();
        var obs = race.slot(screen.cameraCar().index()).lastObservation();
        require(obs.tick() == race.tick() - 1, "observations match the last decision");
        require(obs.ray(4) == race.track().rayToEdge(obs.x(), obs.y(), obs.heading(), 100),
                "the highlighted distance is the rival's forward ray");
        long hash = race.stateHash();
        var visible = app.screenshot(960, 610);
        screen.keyPressed(KeyEvent.VK_T);
        require(!screen.telemetryVisible(), "T hides telemetry");
        var hidden = app.screenshot(960, 610);
        require(visible.getRGB(25, 270) != hidden.getRGB(25, 270), "panel renders on a small screen");
        require(hash == race.stateHash(), "display does not change physics");
    }

    public static void sensorMarkers() {
        double[] values = new double[Observation.SIZE];
        values[Observation.HEADING] = Math.PI / 2;
        values[Observation.AHEAD + 2 * Observation.AHEAD_COUNT] = 8;
        values[Observation.AHEAD + 3 * Observation.AHEAD_COUNT] = 3;
        values[Observation.OTHER_COUNT] = 1;
        values[Observation.OTHERS] = 4;
        values[Observation.OTHERS + 1] = -7;
        for (double rotation : new double[]{0, -Math.PI / 4}) {
            var image = new BufferedImage(300, 300, BufferedImage.TYPE_INT_ARGB);
            var g = image.createGraphics();
            g.translate(150, 150);
            g.rotate(rotation);
            g.scale(10, 10);
            var world = g.getTransform();
            TelemetryOverlay.paintSensors(g, new Observation(values));
            require(world.equals(g.getTransform()), "sensors preserve the camera transform");
            g.dispose();

            // With a southbound car, local forward points down and local right points left.
            double[] points = {-3, 8, 7, 4};
            world.transform(points, 0, points, 0, 2);
            require(image.getRGB((int) points[0], (int) points[1]) == 0xfff8f9ff, "road sample follows the camera");
            int x = (int) points[2], y = (int) points[3];
            require(image.getRGB(x + 23, y - 19) == 0xffff9e5e, "rival brackets stay upright");
            require(image.getRGB(x, y) == 0, "rival stays visible between brackets");

            var empty = new BufferedImage(300, 300, BufferedImage.TYPE_INT_ARGB);
            var noRivals = empty.createGraphics();
            noRivals.setTransform(world);
            double[] solo = values.clone();
            solo[Observation.OTHER_COUNT] = 0;
            TelemetryOverlay.paintSensors(noRivals, new Observation(solo));
            noRivals.dispose();
            require(empty.getRGB(x + 23, y - 19) == 0, "ignore unused rival slots");
        }
    }

    private static void require(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }
}
