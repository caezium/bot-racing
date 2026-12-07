package botracing.game;

import java.awt.Graphics2D;

public interface Screen {

        void update(double elapsedSeconds);

        void paint(Graphics2D g, int w, int h);

        void keyPressed(int keyCode);
}
