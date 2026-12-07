package botracing.game;

import botracing.drivers.DriverEntry;
import botracing.drivers.DriverRegistry;

import javax.swing.JPanel;
import javax.swing.Timer;
import java.awt.Dimension;
import java.awt.Graphics;
import java.awt.Graphics2D;
import java.awt.RenderingHints;
import java.awt.event.KeyEvent;
import java.awt.image.BufferedImage;
import java.util.List;

public final class GameApp extends JPanel {
        private static final long serialVersionUID = 1L;
        public static final int WIDTH = 1280, HEIGHT = 800;

        public record RaceSetup(String trackId, List<DriverEntry> rivals, int laps) {}

        private final transient KeyState keys = new KeyState();
        private final transient List<DriverEntry> available;
        private transient Screen screen;
        private transient RaceSetup lastSetup;

        private CameraMode cameraMode = CameraMode.FIXED;

        private boolean racingLine;
        private final Timer timer;
        private long lastFrame;

        public GameApp() {
                this(DriverRegistry.all());
        }

        public GameApp(List<DriverEntry> available) {
                this.available = List.copyOf(available);
                setPreferredSize(new Dimension(WIDTH, HEIGHT));
                setBackground(Palette.INK);
                setFocusable(true);
                screen = new TitleScreen(this);
                timer = new Timer(8, e -> frame());
                // Skip stale timer events if drawing falls behind.
                timer.setCoalesce(true);
        }

        public void start() {
                lastFrame = System.nanoTime();
                timer.start();
        }

        public void stop() {
                timer.stop();
        }

        private void frame() {
                long now = System.nanoTime();
                double elapsed = Math.min(0.25, (now - lastFrame) / 1e9);
                lastFrame = now;
                screen.update(elapsed);
                repaint();
        }

        public void handleKey(KeyEvent e) {
                if (e.getID() == KeyEvent.KEY_PRESSED) {
                        keys.press(e.getKeyCode());
                        screen.keyPressed(e.getKeyCode());
                } else if (e.getID() == KeyEvent.KEY_RELEASED) {
                        keys.release(e.getKeyCode());
                }
        }

        // Clear held keys so the throttle does not stick when switching windows.
        public void focusLost() {
                keys.clear();
        }

        @Override
        protected void paintComponent(Graphics g) {
                super.paintComponent(g);
                Graphics2D g2 = (Graphics2D) g;
                g2.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
                g2.setRenderingHint(RenderingHints.KEY_TEXT_ANTIALIASING, RenderingHints.VALUE_TEXT_ANTIALIAS_ON);
                screen.paint(g2, getWidth(), getHeight());
        }

        public BufferedImage screenshot(int w, int h) {
                BufferedImage img = new BufferedImage(w, h, BufferedImage.TYPE_INT_RGB);
                Graphics2D g = img.createGraphics();
                g.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
                g.setRenderingHint(RenderingHints.KEY_TEXT_ANTIALIASING, RenderingHints.VALUE_TEXT_ANTIALIAS_ON);
                g.setColor(Palette.INK);
                g.fillRect(0, 0, w, h);
                screen.paint(g, w, h);
                g.dispose();
                return img;
        }

        public void showTitle() { screen = new TitleScreen(this); }

        public void showSetup() { screen = new SetupScreen(this, available, lastSetup); }

        public void startRace(RaceSetup setup) {
                lastSetup = setup;
                keys.clear();
                screen = new RaceScreen(this, setup, new KeyboardDriver(keys), "You");
        }

        public void restartRace() {
                if (lastSetup != null) startRace(lastSetup);
                else showSetup();
        }

        public void showResults(ResultsScreen results) { screen = results; }

        public void setScreen(Screen s) { screen = s; }

        public Screen screen() { return screen; }
        public KeyState keys() { return keys; }
        public List<DriverEntry> available() { return available; }
        public RaceSetup lastSetup() { return lastSetup; }
        public CameraMode cameraMode() { return cameraMode; }

        public void toggleCamera() { cameraMode = cameraMode.next(); }
        public boolean racingLine() { return racingLine; }

        public void toggleRacingLine() { racingLine = !racingLine; }
        void rememberSetup(RaceSetup setup) { lastSetup = setup; }
}
