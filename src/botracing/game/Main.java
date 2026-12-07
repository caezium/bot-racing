package botracing.game;

import javax.swing.JFrame;
import javax.swing.SwingUtilities;
import java.awt.Dimension;
import java.awt.GraphicsEnvironment;
import java.awt.KeyboardFocusManager;
import java.awt.event.WindowAdapter;
import java.awt.event.WindowEvent;

public final class Main {
        private Main() {}

        public static void main(String[] args) {
                if (GraphicsEnvironment.isHeadless()) {
                        System.err.println("The game needs a desktop display. Use ./gym.sh or ./test.sh for headless work.");
                        System.exit(1);
                }
                SwingUtilities.invokeLater(() -> {
                        GameApp app = new GameApp();
                        JFrame frame = new JFrame("Bot Racing");
                        frame.setDefaultCloseOperation(JFrame.EXIT_ON_CLOSE);
                        frame.setContentPane(app);
                        frame.pack();
                        frame.setMinimumSize(new Dimension(960, 640));
                        frame.setLocationRelativeTo(null);

                        // Listen for keys anywhere in the game window.
                        KeyboardFocusManager.getCurrentKeyboardFocusManager().addKeyEventDispatcher(e -> {
                                app.handleKey(e);
                                return false;
                        });
                        frame.addWindowFocusListener(new WindowAdapter() {
                                @Override
                                public void windowLostFocus(WindowEvent e) { app.focusLost(); }
                        });
                        frame.setVisible(true);
                        app.requestFocusInWindow();
                        app.start();
                });
        }
}
