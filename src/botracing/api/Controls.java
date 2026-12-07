package botracing.api;

public final class Controls {

        public static final Controls COAST = new Controls(0, 0, 0, 0);

        public final double throttle;
        public final double brake;
        public final double steering;
        public final double boost;

        public Controls(double throttle, double brake, double steering) {
                this(throttle, brake, steering, 0);
        }

        public Controls(double throttle, double brake, double steering, double boost) {
                this.throttle = throttle;
                this.brake = brake;
                this.steering = steering;
                this.boost = boost;
        }

        public String problem() {
                if (!inRange(throttle, 0, 1)) return "throttle " + throttle + " not in [0, 1]";
                if (!inRange(brake, 0, 1)) return "brake " + brake + " not in [0, 1]";
                if (!inRange(steering, -1, 1)) return "steering " + steering + " not in [-1, 1]";
                if (!inRange(boost, 0, 1)) return "boost " + boost + " not in [0, 1]";
                return null;
        }

        // NaN also fails these comparisons.
        private static boolean inRange(double value, double min, double max) {
                return value >= min && value <= max;
        }

        @Override
        public String toString() {
                return String.format(java.util.Locale.ROOT, "Controls[t=%.3f b=%.3f s=%.3f boost=%.3f]",
                                throttle, brake, steering, boost);
        }
}
