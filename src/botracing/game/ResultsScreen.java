package botracing.game;

import botracing.gym.RunResult;

import java.awt.Graphics2D;
import java.awt.event.KeyEvent;
import java.util.List;
import java.util.Locale;

public final class ResultsScreen implements Screen {
        private final GameApp app;
        private final GameApp.RaceSetup setup;
        private final List<RunResult> results;
        private final String trackName;
        private final String playerName;

        public ResultsScreen(GameApp app, GameApp.RaceSetup setup, List<RunResult> results, String trackName, String playerName) {
                this.app = app;
                this.setup = setup;
                this.results = List.copyOf(results);
                this.trackName = trackName;
                this.playerName = playerName;
                app.rememberSetup(setup);
        }

        public List<RunResult> results() { return results; }

        @Override
        public void update(double elapsedSeconds) {

        }

        @Override
        public void keyPressed(int keyCode) {
                switch (keyCode) {
                        case KeyEvent.VK_ENTER, KeyEvent.VK_R -> app.startRace(setup);
                        case KeyEvent.VK_S -> app.showSetup();
                        case KeyEvent.VK_ESCAPE -> app.showTitle();
                        default -> { }
                }
        }

        @Override
        public void paint(Graphics2D g, int w, int h) {
                g.setColor(Palette.INK);
                g.fillRect(0, 0, w, h);
                int x = 60;
                g.setColor(Palette.TEXT);
                g.setFont(Palette.font(34, true));
                g.drawString("Results", x, 80);
                g.setFont(Palette.font(16, false));
                g.setColor(Palette.MUTED);
                g.drawString(trackName + "  -  " + setup.laps() + " laps", x, 108);

                int[] cols = {x, x + 50, x + 330, x + 470, x + 590};
                int y = 160;
                g.setFont(Palette.font(13, true));
                g.drawString("POS", cols[0], y);
                g.drawString("DRIVER", cols[1], y);
                g.drawString("TIME", cols[2], y);
                g.drawString("BEST LAP", cols[3], y);
                g.drawString("LAPS", cols[4], y);
                y += 14;
                for (RunResult r : results) {
                        y += 34;
                        boolean me = r.name().equals(playerName);
                        if (me) {
                                g.setColor(new java.awt.Color(255, 122, 69, 40));
                                g.fillRoundRect(x - 14, y - 24, w - 2 * x + 28, 34, 10, 10);
                        }
                        g.setFont(Palette.font(18, me));
                        g.setColor(me ? Palette.ACCENT : Palette.TEXT);
                        g.drawString(Integer.toString(r.position()), cols[0], y);
                        g.drawString(r.name(), cols[1], y);
                        // Show a finish time only after a car completes the race.
                        String time = switch (r.status()) {
                                case "FINISHED" -> RunResult.clock(r.totalTime());
                                case "DISQUALIFIED" -> "DSQ";
                                case "RETIRED" -> "DNF";
                                default -> "not finished";
                        };
                        g.drawString(time, cols[2], y);
                        g.drawString(RunResult.clock(r.bestLap()), cols[3], y);
                        g.setFont(Palette.font(14, false));
                        g.setColor(Palette.MUTED);
                        StringBuilder laps = new StringBuilder();
                        for (double t : r.lapTimes()) laps.append(laps.length() == 0 ? "" : "   ").append(String.format(Locale.ROOT, "%.3f", t));
                        g.drawString(laps.length() == 0 ? "-" : laps.toString(), cols[4], y);
                }
                g.setFont(Palette.font(16, false));
                g.setColor(Palette.MUTED);
                g.drawString("Enter race again    S change setup    Esc title", x, h - 50);
        }
}
