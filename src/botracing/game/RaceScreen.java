package botracing.game;

import botracing.drivers.RacingLine;

import botracing.api.Driver;
import botracing.drivers.DriverEntry;
import botracing.gym.RunResult;
import botracing.sim.Car;
import botracing.sim.CarPhysics;
import botracing.sim.Race;
import botracing.sim.RaceConfig;
import botracing.sim.TrackLibrary;

import java.awt.Color;
import java.awt.Graphics2D;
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
        private int playerFinishedTick = -1;
        private int lastResetTick = -1000;
        private double camX, camY;

        private double camAngle;

        private final RacingLine guide;
        private int guideIndex = -1;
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
                guide = new RacingLine(race.track().toInfo(setup.laps()));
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
                guideIndex = -1;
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
                        case KeyEvent.VK_L -> app.toggleRacingLine();
                        case KeyEvent.VK_V -> toggleSpectate();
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
                if (app.racingLine()) paintRacingLine(g, me.speed(), px, py);
                for (Car c : race.cars()) {
                        int i = c.index();
                        double cx = lerp(prevX[i], c.x(), alpha), cy = lerp(prevY[i], c.y(), alpha);
                        double ch = prevH[i] + wrap(c.heading() - prevH[i]) * alpha;
                        float fade = c.status() == Car.Status.RUNNING ? 1f : 0.45f;
                        TrackRenderer.paintCar(g, cx, cy, ch, colors.get(i), i == playerIndex, fade);
                }
                g.setTransform(old);

                g.setFont(Palette.font(12, true));
                for (Car c : race.cars()) {
                        if (c.index() == playerIndex || c.status() == Car.Status.DISQUALIFIED) continue;
                        java.awt.geom.Point2D tag = view.transform(new java.awt.geom.Point2D.Double(
                                        ox + (lerp(prevX[c.index()], c.x(), alpha) - renderer.minX()) * scale,
                                        oy + (lerp(prevY[c.index()], c.y(), alpha) - renderer.minY()) * scale), null);
                        int sx = (int) Math.round(tag.getX()), sy = (int) Math.round(tag.getY());
                        String label = shortName(c.name());
                        int tw = g.getFontMetrics().stringWidth(label);
                        g.setColor(new Color(24, 28, 34, 150));
                        g.fillRoundRect(sx - tw / 2 - 5, sy - 34, tw + 10, 17, 8, 8);
                        g.setColor(Color.WHITE);
                        g.drawString(label, sx - tw / 2, sy - 21);
                }
                paintHud(g, w, h, me);
        }

        private static final double GUIDE_AHEAD = 140;
        private static final double GUIDE_WARNING_SECONDS = 0.7;
        private static final Color GUIDE_GO = new Color(70, 200, 95), GUIDE_EASE = new Color(245, 200, 60),
                        GUIDE_BRAKE = new Color(235, 70, 60);

        void paintRacingLine(Graphics2D g, double speed, double px, double py) {
                guideIndex = guide.nearest(px, py, guideIndex);
                Color[] forecast = guideForecast(speed);
                java.awt.Stroke oldStroke = g.getStroke();
                g.setStroke(new java.awt.BasicStroke(1.3f, java.awt.BasicStroke.CAP_BUTT, java.awt.BasicStroke.JOIN_ROUND));
                for (int k = 0; k < forecast.length; k++) {
                        int i = guideIndex + k;
                        Color base = forecast[k];
                        int alpha = (int) (200 * (1 - 0.7 * k / (double) forecast.length));
                        g.setColor(new Color(base.getRed(), base.getGreen(), base.getBlue(), alpha));
                        g.draw(new java.awt.geom.Line2D.Double(guide.x(i), guide.y(i), guide.x(i + 1), guide.y(i + 1)));
                }
                g.setStroke(oldStroke);
        }

        private Color[] guideForecast(double speed) {
                double spacing = guide.spacing();
                Color[] forecast = new Color[(int) (GUIDE_AHEAD / spacing)];
                double speedSquared = speed * speed;
                double twoDistance = 2 * spacing;
                for (int k = 0; k < forecast.length; k++) {
                        double target = guide.speed(guideIndex + k + 1);
                        double targetSquared = target * target;
                        double resistance = CarPhysics.DRAG * speedSquared + CarPhysics.ROLLING;

                        // Forecast the next speed before deciding which colour to show.
                        double coast = Math.max(0, speedSquared - twoDistance * resistance);
                        double accelerate = Math.max(0, speedSquared + twoDistance * (CarPhysics.ENGINE - resistance));
                        if (coast > targetSquared) {
                                forecast[k] = GUIDE_BRAKE;
                                if (k > 0 && forecast[k - 1] != GUIDE_BRAKE) {
                                        int warning = (int) Math.ceil(Math.sqrt(speedSquared) * GUIDE_WARNING_SECONDS / spacing);
                                        // Put an amber warning before the first red segment.
                                        for (int j = k - 1; j >= Math.max(0, k - warning) && forecast[j] != GUIDE_BRAKE; j--) {
                                                forecast[j] = GUIDE_EASE;
                                        }
                                }
                                speedSquared = Math.max(targetSquared, speedSquared - twoDistance * RacingLine.PLAN_BRAKE);
                        } else if (accelerate > targetSquared) {
                                forecast[k] = GUIDE_EASE;
                                speedSquared = targetSquared;
                        } else {
                                forecast[k] = GUIDE_GO;
                                speedSquared = accelerate;
                        }
                }
                return forecast;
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
                g.drawString("LAP " + lap + " / " + setup.laps(), 130, 52);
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

                int rows = race.standings().size();
                int bx = w - 246;
                g.setColor(Palette.PANEL);
                g.fillRoundRect(bx, 16, 230, 18 + rows * 22, 14, 14);
                g.setFont(Palette.font(13, false));
                for (int i = 0; i < rows; i++) {
                        Car c = race.standings().get(i);
                        int y = 38 + i * 22;
                        g.setColor(colors.get(c.index()));
                        g.fillOval(bx + 30, y - 10, 10, 10);
                        g.setColor(c.index() == me.index() ? Palette.TEXT : Palette.MUTED);
                        g.drawString((i + 1) + "", bx + 12, y);
                        String status = switch (c.status()) {
                                case FINISHED -> "  done";
                                case RETIRED -> "  out";
                                case DISQUALIFIED -> "  DSQ";
                                default -> "";
                        };
                        if (watchedCar >= 0 && c.index() == playerIndex && c.status() == Car.Status.RUNNING) {
                                status = "  parked";
                        }
                        g.drawString(shortName(c.name()) + status, bx + 48, y);
                }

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
                        small = "Esc resume    Enter restart    Q quit to setup    C camera    L racing line";
                }
                if (big != null) centre(g, w, h, big, small);
                if (watchedCar >= 0) {
                        String hint = "Watching " + shortName(me.name()) + "    [ / ] switch    V drive";
                        g.setFont(Palette.font(15, true));
                        int width = g.getFontMetrics().stringWidth(hint);
                        g.setColor(Palette.PANEL);
                        g.fillRoundRect((w - width) / 2 - 12, h - 50, width + 24, 32, 10, 10);
                        g.setColor(Palette.TEXT);
                        g.drawString(hint, (w - width) / 2, h - 29);
                } else if (race.started() && !paused && me.status() == Car.Status.RUNNING && !me.onRoad()) {
                        g.setFont(Palette.font(14, false));
                        g.setColor(Palette.TEXT);
                        String hint = "Off track: R resets you onto the road";
                        g.drawString(hint, (w - g.getFontMetrics().stringWidth(hint)) / 2, h - 30);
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

        static String shortName(String name) {
                return switch (name) {
                        case "Ace (racing line)" -> "Ace";
                        case "Cruiser (centerline)" -> "Cruiser";
                        default -> name;
                };
        }

        private static double lerp(double a, double b, double t) { return a + (b - a) * t; }

        private static double wrap(double a) { return Math.atan2(Math.sin(a), Math.cos(a)); }
}
