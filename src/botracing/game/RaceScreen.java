package botracing.game;

import botracing.api.Driver;
import botracing.drivers.DriverEntry;
import botracing.gym.RunResult;
import botracing.sim.Car;
import botracing.sim.Race;
import botracing.sim.RaceConfig;
import botracing.sim.TrackLibrary;

import java.awt.Color;
import java.awt.Graphics2D;
import java.awt.Rectangle;
import java.awt.event.KeyEvent;
import java.awt.geom.AffineTransform;
import java.awt.image.BufferedImage;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public final class RaceScreen implements Screen {

        private static final int AFTER_FINISH_TICKS = 15 * Race.TICKS_PER_SECOND;
        private static final int MAX_STEPS_PER_FRAME = 8;

        private final GameApp app;
        private final GameApp.RaceSetup setup;
        private final Race race;
        private final TrackRenderer renderer;
        private final int playerIndex;
        private final List<Color> colors = new ArrayList<>();
        private final double[] prevX, prevY, prevH;
        private double accumulator;
        private boolean paused;
        private boolean telemetry;

        boolean telemetryVisible() { return telemetry; }
        private int playerFinishedTick = -1;
        private int lastResetTick = -1000;
        private double camX, camY;

        private double camAngle;

        // A negative index means the player has the camera.
        private int watchedCar = -1;

        public RaceScreen(GameApp app, GameApp.RaceSetup setup, Driver player, String playerName) {
                this.app = app;
                this.setup = setup;
                List<Race.Entrant> entrants = new ArrayList<>();

                for (int i = 0; i < setup.rivals().size(); i++) {
                        DriverEntry e = setup.rivals().get(i);
                        entrants.add(new Race.Entrant(e.displayName(), e.create()));
                        colors.add(Palette.rival(i));
                }
                entrants.add(new Race.Entrant(playerName, player));
                colors.add(Palette.PLAYER);
                playerIndex = entrants.size() - 1;
                race = new Race(TrackLibrary.load(setup.trackId()), RaceConfig.game(setup.laps(), 1), entrants);
                renderer = new TrackRenderer(race.track());
                int n = entrants.size();
                prevX = new double[n];
                prevY = new double[n];
                prevH = new double[n];
                rememberPoses();
                Car me = race.cars().get(playerIndex);
                camX = me.x();
                camY = me.y();
        }

        public Race race() { return race; }

        private void rememberPoses() {
                for (Car c : race.cars()) {
                        prevX[c.index()] = c.x();
                        prevY[c.index()] = c.y();
                        prevH[c.index()] = c.heading();
                }
        }

        @Override
        public void update(double elapsedSeconds) {
                if (paused) return;
                accumulator += elapsedSeconds;
                int steps = 0;
                // Draw as often as Swing allows but always step by the same amount.
                while (accumulator >= Race.DT && steps < MAX_STEPS_PER_FRAME) {
                        stepOnce();
                        accumulator -= Race.DT;
                        steps++;
                }
                if (steps == MAX_STEPS_PER_FRAME) accumulator = 0;
        }

        public void stepOnce() {
                rememberPoses();
                race.stepRace();
                Car me = race.cars().get(playerIndex);
                if (playerFinishedTick < 0 && me.status() != Car.Status.RUNNING) playerFinishedTick = race.tick();
                boolean timeUp = watchedCar < 0 && playerFinishedTick >= 0
                                && race.tick() - playerFinishedTick > AFTER_FINISH_TICKS;
                if (race.isOver() || timeUp) finish();
        }

        public void advanceTicks(int ticks) {
                for (int i = 0; i < ticks && app.screen() == this; i++) stepOnce();
                Car me = cameraCar();
                camX = me.x();
                camY = me.y();
        }

        private void finish() {
                List<RunResult> results = new ArrayList<>();
                for (Car c : race.standings()) results.add(RunResult.of(race, c));
                app.showResults(new ResultsScreen(app, setup, results, race.track().name(), race.cars().get(playerIndex).name()));
        }

        Car cameraCar() {
                return race.cars().get(watchedCar < 0 ? playerIndex : watchedCar);
        }

        private void moveCameraToCar() {
                Car car = cameraCar();
                camX = car.x();
                camY = car.y();
        }

        private void toggleSpectate() {
                if (playerIndex == 0) return;
                watchedCar = watchedCar < 0 ? 0 : -1;
                race.setParked(playerIndex, watchedCar >= 0);
                app.keys().clear();
                moveCameraToCar();
        }

        private void switchRival(int offset) {
                if (watchedCar < 0) return;
                watchedCar = Math.floorMod(watchedCar + offset, playerIndex);
                moveCameraToCar();
        }

        @Override
        public void keyPressed(int keyCode) {
                switch (keyCode) {
                        case KeyEvent.VK_ESCAPE, KeyEvent.VK_P -> paused = !paused;
                        case KeyEvent.VK_R -> {
                                if (!paused && watchedCar < 0 && race.tick() - lastResetTick > 30) {
                                        race.requestReset(playerIndex);
                                        lastResetTick = race.tick();
                                }
                        }
                        case KeyEvent.VK_Q -> { if (paused) app.showSetup(); }
                        case KeyEvent.VK_C -> app.toggleCamera();
                        case KeyEvent.VK_V -> toggleSpectate();
                        case KeyEvent.VK_F3, KeyEvent.VK_T -> telemetry = !telemetry;
                        case KeyEvent.VK_OPEN_BRACKET -> switchRival(-1);
                        case KeyEvent.VK_CLOSE_BRACKET -> switchRival(1);
                        case KeyEvent.VK_ENTER -> {
                                if (paused) app.restartRace();
                                else if (playerFinishedTick >= 0) finish();
                        }
                        default -> { }
                }
        }

        @Override
        public void paint(Graphics2D g, int w, int h) {
                double alpha = paused ? 1 : Math.min(1, accumulator / Race.DT);
                Car me = cameraCar();
                int cameraIndex = me.index();
                double px = lerp(prevX[cameraIndex], me.x(), alpha), py = lerp(prevY[cameraIndex], me.y(), alpha);

                boolean follow = app.cameraMode() == CameraMode.FOLLOW;
                // Follow where the car is moving so the player can see it slide.
                double travel = me.speed() > 1 ? Math.atan2(me.vy(), me.vx()) : me.heading();
                double lead = follow ? Math.min(22, me.speed() * 0.5) : Math.min(14, me.speed() * 0.35);
                double aim = follow ? travel : me.heading();
                double tx = px + Math.cos(aim) * lead, ty = py + Math.sin(aim) * lead;
                double spring = follow ? 0.08 : 0.15;
                camX += (tx - camX) * spring;
                camY += (ty - camY) * spring;
                double scale = TrackRenderer.SCALE;

                g.setColor(Palette.GRASS);
                g.fillRect(0, 0, w, h);
                BufferedImage img = renderer.cachedImage();
                int ox = (int) Math.round(w / 2.0 - (camX - renderer.minX()) * scale);
                int oy = (int) Math.round(h / 2.0 - (camY - renderer.minY()) * scale);

                if (follow) {

                        camAngle += wrap(-Math.PI / 2 - travel - camAngle) * 0.06;
                } else {
                        camAngle += wrap(0 - camAngle) * 0.2;
                }
                AffineTransform view = AffineTransform.getRotateInstance(camAngle, w / 2.0, h / 2.0);
                // Restore the screen coordinates before drawing the HUD.
                AffineTransform old = g.getTransform();
                g.transform(view);
                g.drawImage(img, ox, oy, null);
                g.translate(ox, oy);
                g.scale(scale, scale);
                g.translate(-renderer.minX(), -renderer.minY());
                var slot = race.slot(cameraIndex);
                var observation = slot.lastObservation();
                boolean showData = telemetry && me.isActive() && observation != null
                                && observation.tick() == race.tick() - 1;
                if (showData) TelemetryOverlay.paintSensors(g, observation);
                for (Car c : race.cars()) {
                        int i = c.index();
                        double cx = lerp(prevX[i], c.x(), alpha), cy = lerp(prevY[i], c.y(), alpha);
                        double ch = prevH[i] + wrap(c.heading() - prevH[i]) * alpha;
                        float fade = c.status() == Car.Status.RUNNING ? 1f : 0.45f;
                        TrackRenderer.paintCar(g, cx, cy, ch, colors.get(i), i == playerIndex, fade);
                }
                g.setTransform(old);

                if (!showData) paintNames(g, view, ox, oy, alpha);
                paintHud(g, w, h, me);
                if (showData) TelemetryOverlay.panel(g, h, me.name(), observation, slot.lastDecision());
        }

        private void paintNames(Graphics2D g, AffineTransform view, int ox, int oy, double alpha) {
                double scale = TrackRenderer.SCALE;
                g.setFont(Palette.font(12, true));
                List<Rectangle> occupied = new ArrayList<>();
                for (Car car : race.cars()) {
                        int i = car.index();
                        var centre = view.transform(new java.awt.geom.Point2D.Double(
                                        ox + (lerp(prevX[i], car.x(), alpha) - renderer.minX()) * scale,
                                        oy + (lerp(prevY[i], car.y(), alpha) - renderer.minY()) * scale), null);
                        occupied.add(new Rectangle((int) Math.round(centre.getX()) - 16,
                                        (int) Math.round(centre.getY()) - 16, 32, 32));
                }
                // In a close pack the standings still identify cars whose tags would obscure a rival.
                for (Car car : race.cars()) {
                        if (car.index() == playerIndex || car.status() == Car.Status.DISQUALIFIED) continue;
                        Rectangle body = occupied.get(car.index());
                        String label = car.name().substring(car.name().lastIndexOf(' ') + 1);
                        int width = g.getFontMetrics().stringWidth(label) + 10;
                        Rectangle tag = new Rectangle(body.x + 16 - width / 2, body.y - 19, width, 17);
                        if (occupied.stream().anyMatch(tag::intersects)) continue;
                        occupied.add(tag);
                        g.setColor(new Color(24, 28, 34, 180));
                        g.fillRoundRect(tag.x, tag.y, width, tag.height, 8, 8);
                        g.setColor(Color.WHITE);
                        g.drawString(label, tag.x + 5, tag.y + 13);
                }
        }

        private void paintHud(Graphics2D g, int w, int h, Car me) {
                int position = race.standings().indexOf(me) + 1, cars = race.cars().size();
                int lap = Math.min(setup.laps(), me.laps().completedLaps() + 1);

                g.setColor(Palette.PANEL);
                g.fillRoundRect(16, 16, 230, 104, 14, 14);
                g.setColor(Palette.TEXT);
                g.setFont(Palette.font(34, true));
                g.drawString("P" + position, 30, 58);
                g.setFont(Palette.font(16, false));
                g.setColor(Palette.MUTED);
                g.drawString("/ " + cars, 30 + g.getFontMetrics(Palette.font(34, true)).stringWidth("P" + position) + 6, 58);
                g.setColor(Palette.TEXT);
                g.setFont(Palette.font(14, false));
                g.drawString("LAP " + lap + " / " + setup.laps(), 147, 55);
                g.setFont(Palette.font(20, true));
                double raceTime = me.status() == Car.Status.FINISHED
                                ? (me.finishTick() - Race.COUNTDOWN_TICKS) / Race.TICKS_PER_SECOND : race.raceSeconds();
                g.drawString(RunResult.clock(raceTime), 30, 92);
                double best = Double.NaN;
                for (double t : me.laps().lapTicks()) best = Double.isNaN(best) ? t : Math.min(best, t);
                g.setFont(Palette.font(13, false));
                g.setColor(Palette.MUTED);
                g.drawString("best " + RunResult.clock(best / Race.TICKS_PER_SECOND), 30, 110);

                g.setColor(Palette.PANEL);
                g.fillRoundRect(16, h - 86, 230, 70, 14, 14);
                g.setColor(Palette.TEXT);
                g.setFont(Palette.font(28, true));
                g.drawString(String.format(Locale.ROOT, "%3.0f", me.speed() * 3.6), 30, h - 46);
                g.setFont(Palette.font(13, false));
                g.setColor(Palette.MUTED);
                g.drawString("km/h", 92, h - 46);
                g.drawString("BOOST", 150, h - 58);
                g.setColor(new Color(255, 255, 255, 40));
                g.fillRoundRect(30, h - 36, 200, 8, 8, 8);
                g.setColor(Palette.ACCENT);
                g.fillRoundRect(30, h - 36, (int) Math.round(200 * me.boostEnergy()), 8, 8, 8);

                paintStandings(g, w, h, me);

                int mw = 200, mh = 150, mx = w - mw - 16, my = h - mh - 16;
                g.setColor(Palette.PANEL);
                g.fillRoundRect(mx, my, mw, mh, 14, 14);
                AffineTransform t = renderer.paintFitted(g, mx + 10, my + 10, mw - 20, mh - 20);
                for (Car c : race.cars()) {
                        java.awt.geom.Point2D p = t.transform(new java.awt.geom.Point2D.Double(c.x(), c.y()), null);
                        int r = c.index() == me.index() ? 5 : 4;
                        g.setColor(colors.get(c.index()));
                        g.fillOval((int) p.getX() - r, (int) p.getY() - r, 2 * r, 2 * r);
                }

                String big = null, small = null;
                if (!race.started()) {
                        int left = Race.COUNTDOWN_TICKS - race.tick();
                        big = Integer.toString(left / Race.TICKS_PER_SECOND + 1);
                        small = "Get ready";
                } else if (race.tick() < Race.COUNTDOWN_TICKS + 50) {
                        big = "GO";
                } else if (watchedCar < 0 && me.status() == Car.Status.FINISHED) {
                        big = "P" + position;
                        small = "Finished! Enter for results";
                } else if (watchedCar < 0 && me.status() != Car.Status.RUNNING) {
                        big = me.status() == Car.Status.RETIRED ? "OUT" : "DSQ";
                        small = me.statusReason();
                }
                if (paused) {
                        big = "PAUSED";
                        small = "Esc resume    Enter restart    Q setup    C camera    F3 / T telemetry";
                }
                if (big != null) centre(g, w, h, big, small);
                if (watchedCar >= 0) {
                        paintSpectatorHint(g, w, h, setup.rivals().get(watchedCar));
                } else if (race.started() && !paused && me.status() == Car.Status.RUNNING && !me.onRoad()) {
                        g.setFont(Palette.font(14, false));
                        g.setColor(Palette.TEXT);
                        String hint = "Off track: R resets you onto the road";
                        g.drawString(hint, (w - g.getFontMetrics().stringWidth(hint)) / 2, h - 30);
                }
        }

        private void paintStandings(Graphics2D g, int w, int h, Car me) {
                int rows = race.standings().size();
                // Reserve the minimap's height even when the grid fills all twelve slots.
                int rowHeight = Math.min(40, (h - 210) / rows);
                int width = 268, x = w - width - 16;
                g.setColor(new Color(21, 26, 33, 231));
                g.fillRoundRect(x, 16, width, 12 + rows * rowHeight, 14, 14);
                for (int i = 0; i < rows; i++) {
                        Car car = race.standings().get(i);
                        int y = 22 + i * rowHeight + rowHeight / 2;
                        Color colour = colors.get(car.index());
                        if (car == me) {
                                g.setColor(new Color(255, 255, 255, 21));
                                g.fillRoundRect(x + 5, y - rowHeight / 2, width - 10, rowHeight, 9, 9);
                        }
                        g.setColor(colour);
                        g.fillRoundRect(x + 33, y - 10, 4, 21, 4, 4);
                        g.setFont(Palette.font(13, true));
                        g.setColor(Palette.TEXT);
                        String rank = Integer.toString(i + 1);
                        g.drawString(rank, x + 26 - g.getFontMetrics().stringWidth(rank), y + 5);
                        g.setFont(Palette.font(rowHeight < 36 ? 13 : 14, true));
                        g.drawString(car.name(), x + 46, y - 2);
                        String status = switch (car.status()) {
                                case FINISHED -> "Done";
                                case RETIRED -> "Out";
                                case DISQUALIFIED -> "DSQ";
                                case RUNNING -> !car.isActive() ? "Parked" : "";
                        };
                        g.setFont(Palette.font(12, false));
                        g.setColor(Palette.MUTED);
                        g.drawString(status, x + width - 14 - g.getFontMetrics().stringWidth(status), y - 2);
                        String detail = "Player";
                        if (car.index() != playerIndex) {
                                DriverEntry driver = setup.rivals().get(car.index());
                                detail = driver.model() + "  ·  " + driver.style();
                        }
                        g.setColor(car == me ? Palette.TEXT : new Color(191, 201, 211));
                        g.drawString(detail, x + 46, y + 12);
                }
        }

        private static void paintSpectatorHint(Graphics2D g, int w, int h, DriverEntry driver) {
                String info = driver.displayName() + "   ·   " + driver.model() + "   ·   " + driver.style();
                String keys = "[ / ] switch    V drive";
                g.setFont(Palette.font(14, true));
                var metrics = g.getFontMetrics();
                String line = info + "      " + keys;
                // Keep the controls between the speed panel and minimap at the smallest window size.
                boolean wrap = metrics.stringWidth(line) + 24 > w - 494;
                if (wrap) line = info;
                int width = metrics.stringWidth(line);
                int top = h - (wrap ? 70 : 50);
                g.setColor(Palette.PANEL);
                g.fillRoundRect((w - width) / 2 - 12, top, width + 24, h - top - 18, 10, 10);
                g.setColor(Palette.TEXT);
                g.drawString(line, (w - width) / 2, top + 21);
                if (wrap) {
                        g.setColor(Palette.MUTED);
                        g.drawString(keys, (w - metrics.stringWidth(keys)) / 2, top + 41);
                }
        }

        private static void centre(Graphics2D g, int w, int h, String big, String small) {
                g.setFont(Palette.font(72, true));
                int bw = g.getFontMetrics().stringWidth(big);

                int sw = small == null ? 0 : g.getFontMetrics(Palette.font(16, false)).stringWidth(small);
                int pw = Math.max(bw, sw) + 60;
                g.setColor(new Color(24, 28, 34, 200));
                g.fillRoundRect((w - pw) / 2, h / 2 - 150, pw, small == null ? 100 : 140, 20, 20);
                g.setColor(Palette.TEXT);
                g.drawString(big, (w - bw) / 2, h / 2 - 75);
                if (small != null) {
                        g.setFont(Palette.font(16, false));
                        g.drawString(small, (w - sw) / 2, h / 2 - 35);
                }
        }

        private static double lerp(double a, double b, double t) { return a + (b - a) * t; }

        private static double wrap(double a) { return Math.atan2(Math.sin(a), Math.cos(a)); }
}
