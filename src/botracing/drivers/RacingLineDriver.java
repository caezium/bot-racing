package botracing.drivers;

import botracing.api.Controls;
import botracing.api.Driver;
import botracing.api.Observation;
import botracing.api.TrackInfo;

// Claude reference driver that follows a planned line.
public final class RacingLineDriver implements Driver {
        private double[] lineX, lineY, speed;
        private int count;
        private double spacing;
        private int lastIndex = -1;

        @Override
        public void init(TrackInfo map) {

                RacingLine plan = new RacingLine(map);
                count = plan.size();
                spacing = plan.spacing();
                lineX = plan.xs();
                lineY = plan.ys();
                speed = plan.speeds();
        }

        @Override
        public Controls decide(Observation obs) {
                int here = nearestIndex(obs.x(), obs.y());
                double v = StrictMath.max(0, obs.forwardSpeed());

                double shift = 0;
                for (int k = 0; k < obs.otherCount(); k++) {
                        double ox = obs.otherX(k), oy = obs.otherY(k);
                        if (ox > 2 && ox < 16 && StrictMath.abs(oy) < 2.6 && obs.otherVx(k) < 1) {
                                shift = oy > 0 ? -3.0 : 3.0;
                                break;
                        }
                }

                double lookahead = 6 + v * 0.32;
                int ahead = (here + (int) StrictMath.ceil(lookahead / spacing)) % count;
                double cos = StrictMath.cos(obs.heading()), sin = StrictMath.sin(obs.heading());
                double dx = lineX[ahead] - obs.x(), dy = lineY[ahead] - obs.y();
                double fx = dx * cos + dy * sin, fy = -dx * sin + dy * cos + shift;
                double alpha = StrictMath.atan2(fy, fx);
                double dist = StrictMath.max(1, StrictMath.hypot(fx, fy));
                double wantYaw = 2 * StrictMath.sin(alpha) / dist * StrictMath.max(v, 3);
                double maxYaw = StrictMath.min(StrictMath.min(StrictMath.max(v, 0.1) / 5.5, 2.6), 1.12 * 23 / StrictMath.max(v, 1));
                double steering = clamp(wantYaw / maxYaw, -1, 1);

                int brakePoint = (here + 2) % count;
                double target = speed[brakePoint];
                if (!obs.onRoad()) target = StrictMath.min(target, 18);
                double throttle = v < target ? clamp((target - v) / 2, 0, 1) : 0;
                double brake = v > target + 0.8 ? clamp((v - target) / 3, 0, 1) : 0;
                boolean straight = speed[(here + 15) % count] > v + 6 && StrictMath.abs(steering) < 0.25;
                double boost = straight && obs.boostEnergy() > 0.15 ? 1 : 0;
                return new Controls(throttle, brake, steering, boost);
        }

        // Start the search near the last point to avoid jumping across the track.
        private int nearestIndex(double x, double y) {
                int best = 0;
                double bestD = Double.MAX_VALUE;
                if (lastIndex < 0) {
                        for (int i = 0; i < count; i++) {
                                double d = dist2(i, x, y);
                                if (d < bestD) { bestD = d; best = i; }
                        }
                } else {
                        for (int k = -10; k <= 30; k++) {
                                int i = (lastIndex + k + count) % count;
                                double d = dist2(i, x, y);
                                if (d < bestD) { bestD = d; best = i; }
                        }
                }
                if (lastIndex >= 0 && bestD > 30 * 30) {
                        lastIndex = -1;
                        return nearestIndex(x, y);
                }
                lastIndex = best;
                return best;
        }

        private double dist2(int i, double x, double y) {
                double dx = lineX[i] - x, dy = lineY[i] - y;
                return dx * dx + dy * dy;
        }

        private static double clamp(double v, double lo, double hi) {
                return v < lo ? lo : (v > hi ? hi : v);
        }
}
