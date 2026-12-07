package botracing.game;

import java.awt.event.KeyEvent;
import java.util.HashSet;
import java.util.Set;

public final class KeyState {
        private final Set<Integer> held = new HashSet<>();

        public void press(int keyCode) { held.add(keyCode); }

        public void release(int keyCode) { held.remove(keyCode); }

        public void clear() { held.clear(); }

        public void set(int keyCode, boolean down) {
                if (down) held.add(keyCode);
                else held.remove(keyCode);
        }

        private boolean any(int a, int b) { return held.contains(a) || held.contains(b); }

        public boolean throttle() { return any(KeyEvent.VK_UP, KeyEvent.VK_W); }
        public boolean brake() { return any(KeyEvent.VK_DOWN, KeyEvent.VK_S); }
        public boolean left() { return any(KeyEvent.VK_LEFT, KeyEvent.VK_A); }
        public boolean right() { return any(KeyEvent.VK_RIGHT, KeyEvent.VK_D); }
        public boolean boost() { return any(KeyEvent.VK_SPACE, KeyEvent.VK_SHIFT); }
}
