package botracing.game;

import botracing.drivers.DriverEntry;
import botracing.sim.TrackLibrary;

import java.awt.Graphics2D;
import java.awt.event.KeyEvent;
import java.util.ArrayList;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;

public final class SetupScreen implements Screen {
        public static final int MAX_RIVALS = 5;

        public static final int DEFAULT_LAPS = 3, MIN_LAPS = 1, MAX_LAPS = 10;

        private final GameApp app;
        private final List<DriverEntry> rivals;
        private final List<TrackRenderer> tracks = new ArrayList<>();
        private final Set<Integer> chosen = new LinkedHashSet<>();
        private int trackIndex;
        private int cursor;
        private int laps = DEFAULT_LAPS;
        private String message = "";

        public SetupScreen(GameApp app, List<DriverEntry> rivals, GameApp.RaceSetup previous) {
                this.app = app;
                this.rivals = rivals;
                for (String id : TrackLibrary.SUITE) tracks.add(new TrackRenderer(TrackLibrary.load(id)));
                if (previous != null) {
                        trackIndex = Math.max(0, TrackLibrary.SUITE.indexOf(previous.trackId()));
                        laps = previous.laps();
                        for (DriverEntry e : previous.rivals()) {
                                for (int i = 0; i < rivals.size(); i++) if (rivals.get(i).id().equals(e.id())) chosen.add(i);
                        }
                } else {

                        for (int i = rivals.size() - 1; i >= 0 && chosen.size() < MAX_RIVALS; i--) chosen.add(i);
                }
        }

        @Override
        public void update(double elapsedSeconds) {

        }

        @Override
        public void keyPressed(int keyCode) {
                int n = tracks.size();
                switch (keyCode) {
                        case KeyEvent.VK_LEFT, KeyEvent.VK_A -> trackIndex = (trackIndex + n - 1) % n;
                        case KeyEvent.VK_RIGHT, KeyEvent.VK_D -> trackIndex = (trackIndex + 1) % n;
                        case KeyEvent.VK_UP, KeyEvent.VK_W -> cursor = (cursor + rivals.size() - 1) % rivals.size();
                        case KeyEvent.VK_DOWN, KeyEvent.VK_S -> cursor = (cursor + 1) % rivals.size();
                        case KeyEvent.VK_MINUS, KeyEvent.VK_SUBTRACT, KeyEvent.VK_OPEN_BRACKET -> changeLaps(-1);
                        case KeyEvent.VK_EQUALS, KeyEvent.VK_PLUS, KeyEvent.VK_ADD, KeyEvent.VK_CLOSE_BRACKET -> changeLaps(+1);
                        case KeyEvent.VK_C -> app.toggleCamera();
                        case KeyEvent.VK_L -> app.toggleRacingLine();
                        case KeyEvent.VK_SPACE -> toggle(cursor);
                        case KeyEvent.VK_ENTER -> start();
                        case KeyEvent.VK_ESCAPE -> app.showTitle();
                        default -> { }
                }
        }

        private void changeLaps(int delta) {
                int next = laps + delta;
                if (next < MIN_LAPS || next > MAX_LAPS) {
                        message = "Races are " + MIN_LAPS + " to " + MAX_LAPS + " laps";
                        return;
                }
                laps = next;
                message = "";
        }

        public int laps() { return laps; }

        private void toggle(int i) {
                message = "";
                if (chosen.contains(i)) chosen.remove(i);
                else if (chosen.size() < MAX_RIVALS) chosen.add(i);
                else message = "At most " + MAX_RIVALS + " rivals";
        }

        private void start() {
                List<DriverEntry> list = new ArrayList<>();
                for (int i = 0; i < rivals.size(); i++) if (chosen.contains(i)) list.add(rivals.get(i));
                app.startRace(new GameApp.RaceSetup(TrackLibrary.SUITE.get(trackIndex), list, laps));
        }

        @Override
        public void paint(Graphics2D g, int w, int h) {
                g.setColor(Palette.INK);
                g.fillRect(0, 0, w, h);
                int x = 60;
                g.setColor(Palette.TEXT);
                g.setFont(Palette.font(34, true));
                g.drawString("New race", x, 80);

                TrackRenderer t = tracks.get(trackIndex);
                g.setFont(Palette.font(15, false));
                g.setColor(Palette.MUTED);
                g.drawString("TRACK", x, 130);
                g.setFont(Palette.font(26, true));
                g.setColor(Palette.TEXT);
                g.drawString("<  " + t.track().name() + "  >", x, 165);
                g.setFont(Palette.font(15, false));
                g.setColor(Palette.MUTED);
                g.drawString(String.format(java.util.Locale.ROOT, "%.0f m lap   -  %d %s  +", t.track().length(), laps, laps == 1 ? "lap" : "laps"), x, 190);
                g.drawString("Camera: " + app.cameraMode().label() + "   (C)     Racing line: " + (app.racingLine() ? "On" : "Off") + "   (L)", x, 212);
                t.paintFitted(g, w / 2 + 20, 110, w / 2 - 80, h - 260);

                g.setColor(Palette.MUTED);
                g.drawString("RIVALS (" + chosen.size() + "/" + MAX_RIVALS + ")", x, 245);
                g.setFont(Palette.font(18, false));

                // Show the rows around the cursor so the list fits on screen.
                int visible = Math.max(3, (h - 140 - 280) / 34 + 1);
                int first = Math.max(0, Math.min(cursor - visible / 2, rivals.size() - visible));
                int last = Math.min(rivals.size(), first + visible);
                if (first > 0) { g.setColor(Palette.MUTED); g.drawString("^ " + first + " more", x + 360, 245); }
                if (last < rivals.size()) { g.setColor(Palette.MUTED); g.drawString("v " + (rivals.size() - last) + " more", x + 360, 280 + visible * 34 - 6); }
                for (int i = first; i < last; i++) {
                        int y = 280 + (i - first) * 34;
                        DriverEntry e = rivals.get(i);
                        if (i == cursor) {
                                g.setColor(new java.awt.Color(255, 255, 255, 24));
                                g.fillRoundRect(x - 12, y - 23, w / 2 - 60, 32, 10, 10);
                        }
                        g.setColor(chosen.contains(i) ? Palette.GOOD : Palette.MUTED);
                        g.drawString(chosen.contains(i) ? "[x]" : "[ ]", x, y);
                        g.setColor(Palette.TEXT);
                        g.drawString(e.displayName(), x + 44, y);
                        g.setColor(Palette.MUTED);
                        g.setFont(Palette.font(13, false));
                        String origin = switch (e.kind()) {
                                case BASELINE -> "Claude baseline";
                                case TRAINED -> "AI-trained";
                                case CUSTOM -> "Custom";
                        };
                        g.drawString(origin, x + 360, y);
                        g.setFont(Palette.font(18, false));
                }
                g.setFont(Palette.font(15, false));
                g.setColor(Palette.ACCENT);
                g.drawString(message, x, h - 90);
                g.setColor(Palette.MUTED);
                g.drawString("Left/Right track    - / + laps    C camera    L racing line    Up/Down + Space rivals    Enter race    Esc back", x, h - 50);
        }
}
