package botracing.game;

import botracing.drivers.DriverEntry;
import botracing.sim.TrackLibrary;

import java.awt.Graphics2D;
import java.awt.event.KeyEvent;

public final class TitleScreen implements Screen {
        private final GameApp app;
        private final TrackRenderer preview = new TrackRenderer(TrackLibrary.load(TrackLibrary.SUITE.get(0)));

        public TitleScreen(GameApp app) {
                this.app = app;
        }

        @Override
        public void update(double elapsedSeconds) {

        }

        @Override
        public void keyPressed(int keyCode) {
                if (keyCode == KeyEvent.VK_ENTER || keyCode == KeyEvent.VK_SPACE) app.showSetup();
        }

        @Override
        public void paint(Graphics2D g, int w, int h) {
                g.setColor(Palette.INK);
                g.fillRect(0, 0, w, h);
                preview.paintFitted(g, w / 2 + 40, h / 2 - 200, w / 2 - 120, 400);

                int x = Math.max(60, w / 12);
                g.setColor(Palette.ACCENT);
                g.setFont(Palette.font(64, true));
                g.drawString("BOT RACING", x, h / 2 - 90);
                g.setColor(Palette.TEXT);
                g.setFont(Palette.font(22, false));
                g.drawString("Race against drivers written by AI.", x, h / 2 - 45);

                g.setFont(Palette.font(17, false));
                g.setColor(Palette.MUTED);
                String[] lines = {
                        "Up / W   throttle          Down / S   brake, reverse",
                        "Left / Right or A / D   steer          Space   boost",
                        "R   reset onto the track          Esc   pause",
                        "V   spectate          [ / ]   switch rival",
                        "F3 / T   show sensors and driver controls"
                };
                for (int i = 0; i < lines.length; i++) g.drawString(lines[i], x, h / 2 + 10 + i * 28);

                int trained = 0;
                for (DriverEntry e : app.available()) if (e.kind() == DriverEntry.Kind.TRAINED) trained++;
                g.drawString(app.available().size() + " rivals available (" + trained + " trained)", x, h / 2 + 155);

                g.setColor(Palette.TEXT);
                g.setFont(Palette.font(22, true));
                g.drawString("Press Enter", x, h / 2 + 199);
        }
}
