package botracing.drivers;

import botracing.api.Controls;
import botracing.api.Driver;
import botracing.api.Observation;
import botracing.api.TrackInfo;

// Claude reference driver that follows the middle of the road.
public final class CenterlineDriver implements Driver {

        private static final double PLAN_GRIP = 15;
        private static final double PLAN_BRAKE = 16;
        private static final double TOP_SPEED = 34;

        @Override
        public void init(TrackInfo map) {

        }

        @Override
        public Controls decide(Observation obs) {
                double speed = StrictMath.max(0, obs.forwardSpeed());

                double look = 7 + speed * 0.45;
                int target = 0;
                for (int i = 0; i < Observation.AHEAD_COUNT; i++) {
                        if (Observation.aheadDistance(i) <= look) target = i;
                }
                double angle = StrictMath.atan2(obs.aheadY(target), obs.aheadX(target));
                double steering = clamp(angle * 2.2, -1, 1);

                // Slow early enough for every bend in the look-ahead.
                double safe = TOP_SPEED;
                for (int i = 0; i < Observation.AHEAD_COUNT; i++) {
                        double k = StrictMath.abs(obs.aheadCurvature(i));
                        double cornerSpeed = StrictMath.sqrt(PLAN_GRIP / StrictMath.max(k, 1e-4));
                        double reachable = StrictMath.sqrt(cornerSpeed * cornerSpeed + 2 * PLAN_BRAKE * Observation.aheadDistance(i));
                        safe = StrictMath.min(safe, reachable);
                }

                double throttle = speed < safe ? clamp((safe - speed) / 3, 0, 1) : 0;
                double brake = speed > safe + 1.5 ? clamp((speed - safe) / 5, 0, 1) : 0;
                return new Controls(throttle, brake, steering, 0);
        }

        private static double clamp(double v, double lo, double hi) {
                return v < lo ? lo : (v > hi ? hi : v);
        }
}
