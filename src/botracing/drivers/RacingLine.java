package botracing.drivers;

import botracing.api.TrackInfo;

public final class RacingLine {
        private static final int STRIDE = 3;
        private static final double PLAN_GRIP = 21;

        public static final double PLAN_BRAKE = 24;
        private static final double EDGE_MARGIN = 1.8;

        private final double[] lineX, lineY, speed;
        private final int count;
        private final double spacing;

        public RacingLine(TrackInfo map) {
                count = map.sampleCount() / STRIDE;
                spacing = map.length() / count;
                double[] cx = new double[count], cy = new double[count], nx = new double[count], ny = new double[count];
                for (int i = 0; i < count; i++) {
                        int s = i * STRIDE;
                        cx[i] = map.x(s);
                        cy[i] = map.y(s);
                        nx[i] = -StrictMath.sin(map.heading(s));
                        ny[i] = StrictMath.cos(map.heading(s));
                }
                double limit = map.roadWidth() / 2 - EDGE_MARGIN;
                double[] offset = new double[count];
                for (int iter = 0; iter < 600; iter++) {
                        for (int i = 0; i < count; i++) {
                                int a = (i + count - 1) % count, b = (i + 1) % count;
                                double mx = (cx[a] + nx[a] * offset[a] + cx[b] + nx[b] * offset[b]) / 2;
                                double my = (cy[a] + ny[a] * offset[a] + cy[b] + ny[b] * offset[b]) / 2;
                                // Move sideways toward the neighbours without crossing the edge margin.
                                double wanted = (mx - cx[i]) * nx[i] + (my - cy[i]) * ny[i];
                                offset[i] = clamp(wanted, -limit, limit);
                        }
                }
                lineX = new double[count];
                lineY = new double[count];
                for (int i = 0; i < count; i++) {
                        lineX[i] = cx[i] + nx[i] * offset[i];
                        lineY[i] = cy[i] + ny[i] * offset[i];
                }
                speed = new double[count];
                buildSpeedProfile();
        }

        // Limit speed for turns, then check what the car can brake and accelerate to.
        private void buildSpeedProfile() {
                for (int i = 0; i < count; i++) {
                        double k = StrictMath.abs(curvatureAt(i));
                        speed[i] = StrictMath.min(60, StrictMath.sqrt(PLAN_GRIP / StrictMath.max(k, 1e-4)));
                }
                for (int pass = 0; pass < 2; pass++) {
                        for (int i = count - 1; i >= 0; i--) {
                                double next = speed[(i + 1) % count];
                                speed[i] = StrictMath.min(speed[i], StrictMath.sqrt(next * next + 2 * PLAN_BRAKE * spacing));
                        }
                        for (int i = 0; i < count; i++) {
                                double prev = speed[(i + count - 1) % count];
                                double accel = StrictMath.max(1, 15 - 0.0071 * prev * prev);
                                speed[i] = StrictMath.min(speed[i], StrictMath.sqrt(prev * prev + 2 * accel * spacing));
                        }
                }
        }

        private double curvatureAt(int i) {
                int a = (i + count - 2) % count, b = (i + 2) % count;
                double ax = lineX[a] - lineX[i], ay = lineY[a] - lineY[i];
                double bx = lineX[b] - lineX[i], by = lineY[b] - lineY[i];
                double cross = ax * by - ay * bx;
                double la = StrictMath.hypot(ax, ay), lb = StrictMath.hypot(bx, by), lc = StrictMath.hypot(bx - ax, by - ay);
                return 2 * cross / StrictMath.max(1e-9, la * lb * lc);
        }

        public int size() { return count; }

        public double spacing() { return spacing; }

        public double x(int i) { return lineX[Math.floorMod(i, count)]; }
        public double y(int i) { return lineY[Math.floorMod(i, count)]; }

        public double speed(int i) { return speed[Math.floorMod(i, count)]; }

        public int nearest(double px, double py, int hint) {
                int best = 0;
                double bestD = Double.MAX_VALUE;
                // Look near the last point first so the line follows the correct bend.
                int from = hint < 0 ? 0 : -10, to = hint < 0 ? count - 1 : 30;
                for (int k = from; k <= to; k++) {
                        int i = hint < 0 ? k : Math.floorMod(hint + k, count);
                        double dx = lineX[i] - px, dy = lineY[i] - py, d = dx * dx + dy * dy;
                        if (d < bestD) { bestD = d; best = i; }
                }
                if (hint >= 0 && bestD > 30 * 30) return nearest(px, py, -1);
                return best;
        }

        double[] xs() { return lineX.clone(); }
        double[] ys() { return lineY.clone(); }
        double[] speeds() { return speed.clone(); }

        private static double clamp(double v, double lo, double hi) {
                return v < lo ? lo : (v > hi ? hi : v);
        }
}
