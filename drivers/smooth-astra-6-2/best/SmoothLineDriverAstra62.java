import botracing.api.*;

public class SmoothLineDriverAstra62 implements Driver {
    private int n;
    private double length;
    private double[] x, y, ds, speed2;

    private static double clip(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private int wrap(int i) {
        int r = i % n;
        return r < 0 ? r + n : r;
    }

    private double bend(int a, int b, int c) {
        double ux = x[b] - x[a], uy = y[b] - y[a];
        double vx = x[c] - x[b], vy = y[c] - y[b];
        double wx = ux + vx, wy = uy + vy;
        double den = Math.sqrt((ux * ux + uy * uy) * (vx * vx + vy * vy)
                             * (wx * wx + wy * wy));
        return 2 * (ux * vy - uy * vx) / Math.max(0.0001, den);
    }

    @Override
    public void init(TrackInfo map) {
        length = map.length();
        n = Math.max(32, (int)Math.ceil(length / 2.25));
        x = new double[n];
        y = new double[n];
        ds = new double[n];
        speed2 = new double[n];

        double[] cx = new double[n], cy = new double[n];
        double[] nx = new double[n], ny = new double[n];
        double[] offset = new double[n], k = new double[n], chord = new double[n];
        int m = map.sampleCount();

        for (int i = 0; i < n; i++) {
            double u = i * (double)m / n;
            int j = (int)u, b = (j + 1) % m;
            double f = u - j;
            cx[i] = x[i] = map.x(j) + f * (map.x(b) - map.x(j));
            cy[i] = y[i] = map.y(j) + f * (map.y(b) - map.y(j));
            double h0 = map.heading(j), h1 = map.heading(b);
            double tx = (1 - f) * Math.cos(h0) + f * Math.cos(h1);
            double ty = (1 - f) * Math.sin(h0) + f * Math.sin(h1);
            double norm = Math.max(0.001, Math.hypot(tx, ty));
            nx[i] = -ty / norm;
            ny[i] = tx / norm;
        }

        double room = Math.max(0, map.roadWidth() * 0.5 - 1.65);
        for (int step = 8; step >= 1; step /= 2) {
            if (4 * step >= n) continue;
            for (int pass = 0; pass < 130; pass++) {
                for (int i = 0; i < n; i++) {
                    int b = wrap(i + step);
                    k[i] = bend(wrap(i - step), i, b);
                    double dx = x[b] - x[i], dy = y[b] - y[i];
                    chord[i] = Math.max(0.1, Math.sqrt(dx * dx + dy * dy));
                }
                for (int i = 0; i < n; i++) {
                    int a = wrap(i - step), b = wrap(i + step);
                    double left = chord[a], right = chord[i];
                    double area = left * right;
                    // Interpolate curvature by distance along the line, not
                    // by centerline index (the two differ most at an apex).
                    double mean = (right * k[a] + left * k[b]) / (left + right);
                    double bias = 0.5 * area / (27 * 27 + 1100000 * k[i] * k[i]);
                    double move = 0.16 * area * ((1 + bias) * k[i] - mean);
                    offset[i] = clip(offset[i] + clip(move, -0.55, 0.55), -room, room);
                    x[i] = cx[i] + nx[i] * offset[i];
                    y[i] = cy[i] + ny[i] * offset[i];
                }
            }
        }

        for (int i = 0; i < n; i++) {
            int b = wrap(i + 1);
            ds[i] = Math.max(0.05, Math.hypot(x[b] - x[i], y[b] - y[i]));
            double broad = Math.abs(bend(wrap(i - 3), i, wrap(i + 3)));
            double local = Math.abs(bend(wrap(i - 1), i, b));
            double curv = Math.max(0.90 * local, 0.75 * broad + 0.25 * local);
            speed2[i] = Math.min(56 * 56, 23.55 / Math.max(0.001, curv));
        }

        for (int pass = 0; pass < 2; pass++) {
            for (int i = n - 1; i >= 0; i--) {
                int b = wrap(i + 1);
                // Drag helps most at the fast end of a braking zone.
                double decel = 26.5 + 0.0048 * speed2[b];
                speed2[i] = Math.min(speed2[i], speed2[b] + 2 * decel * ds[i]);
            }
        }
    }

    @Override
    public Controls decide(Observation o) {
        if (!o.started()) return new Controls(0, 0, 0, 0);

        double v = Math.max(0, o.forwardSpeed());
        double delay = 0.075;
        double px = o.x() + delay * o.vx();
        double py = o.y() + delay * o.vy();
        double h = o.heading() + delay * o.yawRate();

        int seed = (int)Math.floor(o.trackS() * n / length);
        int seg = wrap(seed);
        double frac = 0, best = Double.MAX_VALUE;
        for (int d = -10; d <= 12; d++) {
            int a = wrap(seed + d), b = wrap(a + 1);
            double dx = x[b] - x[a], dy = y[b] - y[a];
            double ex = px - x[a], ey = py - y[a];
            double f = clip((ex * dx + ey * dy) / (ds[a] * ds[a]), 0, 1);
            ex -= f * dx;
            ey -= f * dy;
            double r = ex * ex + ey * ey;
            if (r < best) {
                best = r;
                seg = a;
                frac = f;
            }
        }

        double dist = frac * ds[seg] + 4.25 + 0.28 * v;
        int a = seg;
        for (int j = 0; j < n && dist > ds[a]; j++) {
            dist -= ds[a];
            a = wrap(a + 1);
        }
        int b = wrap(a + 1);
        double f = clip(dist / ds[a], 0, 1);
        double dx = x[a] + f * (x[b] - x[a]) - px;
        double dy = y[a] + f * (y[b] - y[a]) - py;
        double ch = Math.cos(h), sh = Math.sin(h);
        double right = dy * ch - dx * sh;
        double forward = dx * ch + dy * sh;
        double curvature = 2 * right / Math.max(1, dx * dx + dy * dy);
        double maxYaw = Math.min(2.6, Math.min(Math.max(0.15, v / 5.5),
                                               25.76 / Math.max(1, v)));
        double steer = curvature * Math.max(v, 3) / maxYaw;
        if (forward < 0) steer = right >= 0 ? 1 : -1;

        int next = wrap(seg + 1), prev = wrap(seg - 1);
        double target2 = speed2[seg] + frac * (speed2[next] - speed2[seg]);
        double target = Math.sqrt(target2);
        double slope0 = (speed2[next] - speed2[prev]) / (ds[prev] + ds[seg]);
        double slope1 = (speed2[wrap(next + 1)] - speed2[seg]) / (ds[seg] + ds[next]);
        double feed = clip(0.46 * (slope0 + frac * (slope1 - slope0)), -35, 16);
        if (best > 4) {
            target *= clip(1 - 0.045 * (Math.sqrt(best) - 2), 0.70, 1);
            feed = Math.min(feed, 0);
        }
        if (!o.onRoad()) {
            target = Math.min(target, 17);
            feed = Math.min(feed, 0);
        }

        double accel = 3.8 * (target - v) + feed + 0.4 + 0.0071 * v * v;
        double throttle = clip(accel / 15, 0, 1);
        double brake = clip(-accel / 30, 0, 1);
        double boost = 0;
        if (target > v + 0.7 && best < 5 && Math.abs(steer) < 0.94
                && o.boostEnergy() > 0.008 && o.onRoad())
            boost = clip((accel - 15) / 9, 0, 1);
        return new Controls(throttle, brake, clip(steer, -1, 1), boost);
    }
}
