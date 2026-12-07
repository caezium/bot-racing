package botracing.sim;

import botracing.api.TrackInfo;

import java.util.ArrayList;
import java.util.List;

// One track shape is shared by the cars, sensors and drawing.
public final class Track {

        public static final int GATE_COUNT = 12;

        public static final double RUNOFF = 6.0;

        public static final double SPACING = 1.0;

        public record Projection(double x, double y, double s, double offset, double heading) {}

        public record Sample(double x, double y, double heading, double curvature) {}

        private final String id;
        private final String name;
        private final double roadWidth;
        private final double[] xs;
        private final double[] ys;
        private final double[] headings;
        private final double[] curvatures;
        private final double[] cumulative;
        private final double length;

        private final double[] leftX, leftY, rightX, rightY;

        public Track(String id, String name, double roadWidth, List<double[]> control) {
                if (control.size() < 4) throw new IllegalArgumentException("A track needs at least 4 control points");
                this.id = id;
                this.name = name;
                this.roadWidth = roadWidth;
                List<double[]> dense = splineThrough(control);
                double[][] resampled = resample(dense);
                xs = resampled[0];
                ys = resampled[1];
                int n = xs.length;
                cumulative = new double[n + 1];
                for (int i = 0; i < n; i++) {
                        int j = (i + 1) % n;
                        cumulative[i + 1] = cumulative[i] + StrictMath.hypot(xs[j] - xs[i], ys[j] - ys[i]);
                }
                length = cumulative[n];
                headings = new double[n];
                for (int i = 0; i < n; i++) {
                        int a = Math.floorMod(i - 1, n), b = (i + 1) % n;
                        headings[i] = StrictMath.atan2(ys[b] - ys[a], xs[b] - xs[a]);
                }
                curvatures = smoothedCurvature(headings, length / n);
                leftX = new double[n];
                leftY = new double[n];
                rightX = new double[n];
                rightY = new double[n];
                double half = roadWidth / 2;
                for (int i = 0; i < n; i++) {
                        double nx = -StrictMath.sin(headings[i]), ny = StrictMath.cos(headings[i]);
                        rightX[i] = xs[i] + nx * half;
                        rightY[i] = ys[i] + ny * half;
                        leftX[i] = xs[i] - nx * half;
                        leftY[i] = ys[i] - ny * half;
                }
        }

        private static List<double[]> splineThrough(List<double[]> c) {
                List<double[]> out = new ArrayList<>();
                int n = c.size();
                for (int i = 0; i < n; i++) {
                        double[] a = c.get(Math.floorMod(i - 1, n)), b = c.get(i), p = c.get((i + 1) % n), d = c.get((i + 2) % n);
                        int steps = (int) StrictMath.ceil(StrictMath.hypot(p[0] - b[0], p[1] - b[1]) * 4);
                        for (int k = 0; k < steps; k++) {
                                double t = (double) k / steps;
                                out.add(new double[]{spline(a[0], b[0], p[0], d[0], t), spline(a[1], b[1], p[1], d[1], t)});
                        }
                }
                return out;
        }

        private static double spline(double a, double b, double c, double d, double t) {
                return .5 * ((2 * b) + (-a + c) * t + (2 * a - 5 * b + 4 * c - d) * t * t + (-a + 3 * b - 3 * c + d) * t * t * t);
        }

        private static double[][] resample(List<double[]> dense) {
                double total = 0;
                int n = dense.size();
                for (int i = 0; i < n; i++) {
                        double[] p = dense.get(i), q = dense.get((i + 1) % n);
                        total += StrictMath.hypot(q[0] - p[0], q[1] - p[1]);
                }
                int count = (int) StrictMath.round(total / SPACING);
                double step = total / count;
                double[] rx = new double[count], ry = new double[count];
                int seg = 0;
                double segStart = 0;
                for (int k = 0; k < count; k++) {
                        double target = k * step;
                        while (true) {
                                double[] p = dense.get(seg), q = dense.get((seg + 1) % n);
                                double len = StrictMath.hypot(q[0] - p[0], q[1] - p[1]);
                                if (segStart + len >= target || seg == n - 1) {
                                        double t = len > 0 ? (target - segStart) / len : 0;
                                        rx[k] = p[0] + (q[0] - p[0]) * t;
                                        ry[k] = p[1] + (q[1] - p[1]) * t;
                                        break;
                                }
                                segStart += len;
                                seg++;
                        }
                }
                return new double[][]{rx, ry};
        }

        private static double[] smoothedCurvature(double[] h, double ds) {
                int n = h.length, w = 4;
                double[] k = new double[n];
                for (int i = 0; i < n; i++) {
                        k[i] = MathUtil.wrapAngle(h[(i + w) % n] - h[Math.floorMod(i - w, n)]) / (2 * w * ds);
                }
                return k;
        }

        public String id() { return id; }
        public String name() { return name; }
        public double length() { return length; }
        public double roadWidth() { return roadWidth; }
        public double halfWidth() { return roadWidth / 2; }
        public double wallDistance() { return roadWidth / 2 + RUNOFF; }
        public int sampleCount() { return xs.length; }
        public double x(int i) { return xs[Math.floorMod(i, xs.length)]; }
        public double y(int i) { return ys[Math.floorMod(i, ys.length)]; }

        public double wrap(double s) {
                double r = s % length;
                return r < 0 ? r + length : r;
        }

        public Sample sample(double s) {
                s = wrap(s);
                int n = xs.length;
                int i = Math.min(n - 1, (int) (s / (length / n)));

                while (i > 0 && cumulative[i] > s) i--;
                while (i < n - 1 && cumulative[i + 1] <= s) i++;
                int j = (i + 1) % n;
                double t = (s - cumulative[i]) / (cumulative[i + 1] - cumulative[i]);
                double heading = headings[i] + MathUtil.wrapAngle(headings[j] - headings[i]) * t;
                return new Sample(xs[i] + (xs[j] - xs[i]) * t, ys[i] + (ys[j] - ys[i]) * t,
                                MathUtil.wrapAngle(heading), curvatures[i] + (curvatures[j] - curvatures[i]) * t);
        }

        // Find where the car is along the road and how far it is from the middle.
        public Projection project(double x, double y) {
                int n = xs.length;
                double best = Double.POSITIVE_INFINITY, bx = 0, by = 0, bs = 0, bh = 0;
                for (int i = 0; i < n; i++) {
                        int j = (i + 1) % n;
                        double dx = xs[j] - xs[i], dy = ys[j] - ys[i];
                        double t = MathUtil.clamp(((x - xs[i]) * dx + (y - ys[i]) * dy) / (dx * dx + dy * dy), 0, 1);
                        double px = xs[i] + t * dx, py = ys[i] + t * dy;
                        double d = (x - px) * (x - px) + (y - py) * (y - py);
                        if (d < best) {
                                best = d;
                                bx = px;
                                by = py;
                                bs = cumulative[i] + t * (cumulative[i + 1] - cumulative[i]);
                                bh = StrictMath.atan2(dy, dx);
                        }
                }
                double offset = (x - bx) * -StrictMath.sin(bh) + (y - by) * StrictMath.cos(bh);
                return new Projection(bx, by, wrap(bs), offset, bh);
        }

        public double gateS(int g) {
                return g * length / GATE_COUNT;
        }

        public double crossing(int g, double x0, double y0, double x1, double y1) {
                Sample p = sample(gateS(g % GATE_COUNT));
                double tx = StrictMath.cos(p.heading()), ty = StrictMath.sin(p.heading());
                double d0 = (x0 - p.x()) * tx + (y0 - p.y()) * ty;
                double d1 = (x1 - p.x()) * tx + (y1 - p.y()) * ty;
                if (d0 > 0 || d1 <= 0 || d1 - d0 < 1e-12) return -1;
                double f = -d0 / (d1 - d0);
                double cx = x0 + (x1 - x0) * f, cy = y0 + (y1 - y0) * f;
                double lateral = -(cx - p.x()) * ty + (cy - p.y()) * tx;
                return StrictMath.abs(lateral) <= wallDistance() ? f : -1;
        }

        // Return the nearest road edge in this direction, up to the range limit.
        public double rayToEdge(double x, double y, double angle, double maxDistance) {
                double dx = StrictMath.cos(angle), dy = StrictMath.sin(angle);
                double best = maxDistance;
                best = rayAgainst(leftX, leftY, x, y, dx, dy, best);
                best = rayAgainst(rightX, rightY, x, y, dx, dy, best);
                return best;
        }

        private static double rayAgainst(double[] ex, double[] ey, double x, double y, double dx, double dy, double best) {
                int n = ex.length;
                double reach = best + 2;
                for (int i = 0; i < n; i++) {
                        double ax = ex[i], ay = ey[i];

                        if (StrictMath.abs(ax - x) > reach || StrictMath.abs(ay - y) > reach) continue;
                        int j = (i + 1) % n;
                        double sx = ex[j] - ax, sy = ey[j] - ay;
                        double denom = dx * sy - dy * sx;
                        if (StrictMath.abs(denom) < 1e-12) continue;
                        double qx = ax - x, qy = ay - y;
                        double t = (qx * sy - qy * sx) / denom;
                        double u = (qx * dy - qy * dx) / denom;
                        if (t >= 0 && t < best && u >= 0 && u <= 1) best = t;
                }
                return best;
        }

        public TrackInfo toInfo(int laps) {
                return new TrackInfo(name, roadWidth, wallDistance(), length, GATE_COUNT, laps, xs, ys, headings, curvatures);
        }

        public double[][] edges() {
                return new double[][]{leftX.clone(), leftY.clone(), rightX.clone(), rightY.clone()};
        }

        public double curvature(int i) { return curvatures[Math.floorMod(i, curvatures.length)]; }
        public double heading(int i) { return headings[Math.floorMod(i, headings.length)]; }
}
