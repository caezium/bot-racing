package botracing.sim;

public final class MathUtil {
        private MathUtil() {}

        public static double clamp(double n, double min, double max) {
                return n < min ? min : (n > max ? max : n);
        }

        public static double wrapAngle(double a) {
                return StrictMath.atan2(StrictMath.sin(a), StrictMath.cos(a));
        }

        public static double approach(double a, double b, double step) {
                return a + clamp(b - a, -step, step);
        }
}
