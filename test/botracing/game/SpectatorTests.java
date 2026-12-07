package botracing.game;

import botracing.drivers.DriverRegistry;
import botracing.sim.Car;
import botracing.sim.Race;

import java.awt.event.KeyEvent;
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
        require(screen.cameraCar().name().startsWith("Ace"), "first rival is watched");
        double x = player.x(), y = player.y();
        app.keys().set(KeyEvent.VK_UP, true);
        screen.keyPressed(KeyEvent.VK_R);
        screen.advanceTicks(120);
        require(player.speed() == 0 && player.x() == x && player.y() == y, "player stays parked");
        screen.keyPressed(KeyEvent.VK_CLOSE_BRACKET);
        require(screen.cameraCar().name().startsWith("Cruiser"), "next rival is watched");
        screen.keyPressed(KeyEvent.VK_OPEN_BRACKET);
        require(screen.cameraCar().name().startsWith("Ace"), "previous rival is watched");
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

    private static void require(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }
}
