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

    private static int[] standings(String model, String style) {
        var rival = new DriverEntry("test", "Test Racer", "", DriverEntry.Kind.CUSTOM,
                CenterlineDriver::new, model, style);
        var app = new GameApp(List.of(rival));
        app.startRace(new GameApp.RaceSetup("harbor-loop", List.of(rival), 1));
        return app.screenshot(960, 610).getRGB(676, 16, 268, 92, null, 0, 268);
    }

    static void driverLabels() {
        int[] original = standings("Astra 6.3", "All-rounder");
        Check.that(!java.util.Arrays.equals(original, standings("Gemini 4 Carbon", "All-rounder")),
                "model is visible without spectator mode");
        Check.that(!java.util.Arrays.equals(original, standings("Astra 6.3", "Defensive")),
                "driving style is visible without spectator mode");
    }

    static void fullGrid() {
        var rivals = new ArrayList<DriverEntry>();
        var colours = new java.util.HashSet<java.awt.Color>();
        colours.add(botracing.game.Palette.PLAYER);
        for (int i = 0; i < 12; i++) {
            rivals.add(new DriverEntry("test-" + i, "Test Driver " + i, "", DriverEntry.Kind.CUSTOM, CenterlineDriver::new));
            if (i < 11) Check.that(colours.add(botracing.game.Palette.rival(i)), "distinct colour for each rival");
        }
        GameApp app = new GameApp(rivals);
        app.showSetup();
        for (int i = 0; i < 7; i++) {
            app.screen().keyPressed(KeyEvent.VK_UP);
            app.screen().keyPressed(KeyEvent.VK_SPACE);
        }
        for (int i = 0; i < 7; i++) app.screen().keyPressed(KeyEvent.VK_EQUALS);
        app.screenshot(960, 610);
        app.screen().keyPressed(KeyEvent.VK_ENTER);
        RaceScreen screen = (RaceScreen) app.screen();
        Check.equal(12, screen.race().cars().size(), "selection stops at 11 rivals plus the player");
        Check.equal("Test Driver 1", screen.race().cars().get(0).name(), "twelfth selection rejected");
        screen.advanceTicks(Race.COUNTDOWN_TICKS + 5);
        Check.equal(7, screen.race().slot(0).lastObservation().otherCount(), "sensors still see seven nearest rivals");
        screen.keyPressed(KeyEvent.VK_V);
        screen.keyPressed(KeyEvent.VK_OPEN_BRACKET);
        screen.keyPressed(KeyEvent.VK_T);
        app.screenshot(960, 610);
        screen.advanceTicks(74000);
        Check.that(app.screen() instanceof ResultsScreen, "full grid race ends");
        Check.equal(12, ((ResultsScreen) app.screen()).results().size(), "all positions listed");
        var first = app.screenshot(960, 610);
        for (int i = 0; i < 12; i++) app.screen().keyPressed(KeyEvent.VK_RIGHT);
        var last = app.screenshot(960, 610);
        Check.that(!java.util.Arrays.equals(first.getRGB(510, 140, 440, 30, null, 0, 440),
                last.getRGB(510, 140, 440, 30, null, 0, 440)), "lap headings change when scrolling");
        app.screen().keyPressed(KeyEvent.VK_S);
        app.screen().keyPressed(KeyEvent.VK_ENTER);
        Check.equal(11, app.lastSetup().rivals().size(), "full selection survives returning to setup");
    }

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
