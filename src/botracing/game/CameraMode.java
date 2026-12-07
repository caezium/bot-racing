package botracing.game;

public enum CameraMode {

        FIXED("Fixed (north up)"),

        FOLLOW("Follow heading");

        private final String label;

        CameraMode(String label) { this.label = label; }

        public String label() { return label; }

        public CameraMode next() { return this == FIXED ? FOLLOW : FIXED; }
}
