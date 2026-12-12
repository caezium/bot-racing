package botracing.game;

import java.awt.Color;
import java.awt.Font;

public final class Palette {
        private Palette() {}

        public static final Color GRASS = new Color(150, 192, 126);
        public static final Color RUNOFF = new Color(226, 214, 180);
        public static final Color WALL = new Color(70, 74, 82);
        public static final Color ROAD = new Color(88, 94, 104);
        public static final Color EDGE = new Color(245, 245, 240);
        public static final Color INK = new Color(24, 28, 34);
        public static final Color PANEL = new Color(24, 28, 34, 210);
        public static final Color TEXT = new Color(244, 244, 238);
        public static final Color MUTED = new Color(160, 168, 176);
        public static final Color ACCENT = new Color(255, 122, 69);
        public static final Color GOOD = new Color(126, 214, 140);

        public static final Color PLAYER = new Color(255, 122, 69);
        private static final Color[] RIVALS = {
                new Color(74, 144, 226), new Color(126, 87, 194), new Color(46, 170, 140),
                new Color(240, 196, 64), new Color(226, 84, 124), new Color(120, 130, 140), new Color(90, 200, 230),
                new Color(206, 48, 52), new Color(238, 240, 246), new Color(112, 203, 65), new Color(232, 137, 235)
        };

        public static Color rival(int i) {
                return RIVALS[i % RIVALS.length];
        }

        public static Font font(int size, boolean bold) {
                return new Font(Font.SANS_SERIF, bold ? Font.BOLD : Font.PLAIN, size);
        }
}
