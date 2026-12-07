package botracing;

import botracing.drivers.CenterlineDriver;
import botracing.drivers.DriverEntry;
import botracing.drivers.DriverRegistry;
import botracing.game.GameApp;
import botracing.game.KeyboardDriver;
import botracing.game.RaceScreen;
import botracing.game.ResultsScreen;
import botracing.game.SetupScreen;
import botracing.game.TitleScreen;
import botracing.sim.Car;
import botracing.sim.Race;
import botracing.train.TrainTests;

import javax.imageio.ImageIO;
import java.awt.event.KeyEvent;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

/**
 * Paints the real game screens into PNG files under build/ui (Swing windows cannot open in
 * a headless sandbox) and checks that the keyboard driver moves the player's car.
 */
final class UiTests {
    private UiTests() {}

    static void renderScreens() throws Exception {
        Path out = Path.of("build/ui");
        Files.createDirectories(out);
        List<DriverEntry> rivals = new ArrayList<>(DriverRegistry.baselines());
        rivals.addAll(DriverRegistry.trained(TrainTests.mockDriversDir()));   // the mock-trained driver, if the train test ran
        GameApp app = new GameApp(rivals);
        int w = GameApp.WIDTH, h = GameApp.HEIGHT;

        Check.that(app.screen() instanceof TitleScreen, "starts on the title");
        ImageIO.write(app.screenshot(w, h), "png", out.resolve("title.png").toFile());

        app.screen().keyPressed(KeyEvent.VK_ENTER);
        Check.that(app.screen() instanceof SetupScreen, "Enter opens setup");
        app.screen().keyPressed(KeyEvent.VK_RIGHT);
        SetupScreen setupScreen = (SetupScreen) app.screen();
        Check.equal(SetupScreen.DEFAULT_LAPS, setupScreen.laps(), "default race length");
        setupScreen.keyPressed(KeyEvent.VK_EQUALS);
        Check.equal(SetupScreen.DEFAULT_LAPS + 1, setupScreen.laps(), "+ adds a lap");
        setupScreen.keyPressed(KeyEvent.VK_MINUS);
        for (int i = 0; i < 20; i++) setupScreen.keyPressed(KeyEvent.VK_MINUS);
        Check.equal(SetupScreen.MIN_LAPS, setupScreen.laps(), "lap count never goes below the minimum");
        for (int i = 0; i < 20; i++) setupScreen.keyPressed(KeyEvent.VK_EQUALS);
        Check.equal(SetupScreen.MAX_LAPS, setupScreen.laps(), "lap count never goes above the maximum");
        while (setupScreen.laps() > SetupScreen.DEFAULT_LAPS) setupScreen.keyPressed(KeyEvent.VK_MINUS);
        ImageIO.write(app.screenshot(w, h), "png", out.resolve("setup.png").toFile());

        // Keyboard smoke test: hold throttle, the player's car moves forward after the countdown.
        app.screen().keyPressed(KeyEvent.VK_ENTER);
        Check.that(app.screen() instanceof RaceScreen, "Enter starts the race");
        RaceScreen keyboardRace = (RaceScreen) app.screen();
        Car player = keyboardRace.race().cars().get(keyboardRace.race().cars().size() - 1);
        app.keys().set(KeyEvent.VK_UP, true);
        keyboardRace.advanceTicks(Race.COUNTDOWN_TICKS + 120);
        Check.that(player.speed() > 15, "holding Up accelerates the player: " + player.speed());
        ImageIO.write(app.screenshot(w, h), "png", out.resolve("race-start.png").toFile());
        Check.that(app.cameraMode() == botracing.game.CameraMode.FIXED, "camera starts fixed");
        keyboardRace.keyPressed(KeyEvent.VK_C);
        Check.that(app.cameraMode() == botracing.game.CameraMode.FOLLOW, "C switches to the follow camera");
        for (int i = 0; i < 40; i++) app.screenshot(w, h);   // let the eased rotation settle
        ImageIO.write(app.screenshot(w, h), "png", out.resolve("race-follow-camera.png").toFile());
        Check.that(!app.racingLine(), "racing line starts hidden");
        keyboardRace.keyPressed(KeyEvent.VK_L);
        Check.that(app.racingLine(), "L shows the racing line");
        ImageIO.write(app.screenshot(w, h), "png", out.resolve("race-racing-line.png").toFile());
        keyboardRace.keyPressed(KeyEvent.VK_L);
        keyboardRace.keyPressed(KeyEvent.VK_ESCAPE);
        ImageIO.write(app.screenshot(w, h), "png", out.resolve("race-paused.png").toFile());
        keyboardRace.keyPressed(KeyEvent.VK_ESCAPE);
        keyboardRace.keyPressed(KeyEvent.VK_C);
        Check.that(app.cameraMode() == botracing.game.CameraMode.FIXED, "C switches back");
        app.keys().clear();
        keyboardRace.keyPressed(KeyEvent.VK_R);
        keyboardRace.advanceTicks(1);
        Check.that(player.speed() == 0 && player.resets() == 1, "R resets the car onto the track");
        Check.that(new KeyboardDriver(app.keys()).decide(null).problem() == null, "keyboard controls are always legal");

        // A full race with an autopilot in the player's seat, for the mid-race and results screenshots.
        GameApp.RaceSetup setup = new GameApp.RaceSetup("pine-esses", rivals, 3);
        RaceScreen race = new RaceScreen(app, setup, new CenterlineDriver(), "You");
        app.setScreen(race);
        race.advanceTicks(Race.COUNTDOWN_TICKS + 14 * Race.TICKS_PER_SECOND);
        ImageIO.write(app.screenshot(w, h), "png", out.resolve("race.png").toFile());
        race.advanceTicks(20_000);
        Check.that(app.screen() instanceof ResultsScreen, "race ends on the results screen");
        ResultsScreen results = (ResultsScreen) app.screen();
        Check.equal(rivals.size() + 1, results.results().size(), "every car listed");
        Check.that(results.results().stream().filter(r -> r.name().equals("You")).findFirst().orElseThrow().lapTimes().size() == 3,
                "player's three lap times shown");
        ImageIO.write(app.screenshot(w, h), "png", out.resolve("results.png").toFile());

        app.screen().keyPressed(KeyEvent.VK_ENTER);
        Check.that(app.screen() instanceof RaceScreen, "Enter on results restarts the race");
        System.out.println("      wrote build/ui/title.png, setup.png, race-start.png, race.png, results.png");
    }
}
