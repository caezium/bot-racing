import botracing.api.*;

public class DefenderDriverAstra62 implements Driver {
    private int n;
    private double ds, limit, cover;
    private double[] cx, cy, nx, ny, off, x, y, curv, len, v2, roadK;

    private static double clip(double x, double lo, double hi) {
        return Math.max(lo, Math.min(hi, x));
    }

    private int w(int i) {
        int j = i % n;
        return j < 0 ? j + n : j;
    }

    private void place(int i) {
        x[i] = cx[i] + nx[i] * off[i];
        y[i] = cy[i] + ny[i] * off[i];
    }

    private double bend(int a, int i, int b) {
        double ux = x[i] - x[a], uy = y[i] - y[a];
        double vx = x[b] - x[i], vy = y[b] - y[i];
        double dx = ux + vx, dy = uy + vy;
        return 2 * (ux * vy - uy * vx) / Math.sqrt(Math.max(1e-9,
                (ux * ux + uy * uy) * (vx * vx + vy * vy) * (dx * dx + dy * dy)));
    }

    private void relax(int s, int passes, double weight) {
        for (int p = 0; p < passes; p++) {
            for (int i = 0; i < n; i++)
                curv[i] = bend(w(i - s), i, w(i + s));
            for (int i = 0; i < n; i++) {
                int a = w(i - s), b = w(i + s);
                double dx = x[b] - x[i], dy = y[b] - y[i];
                double ux = x[i] - x[a], uy = y[i] - y[a];
                double product = Math.sqrt((dx * dx + dy * dy) * (ux * ux + uy * uy));
                double move = 0.18 * product * (curv[i] - weight * (curv[a] + curv[b]));
                off[i] = clip(off[i] + clip(move, -0.35, 0.35), -limit, limit);
            }
            for (int i = 0; i < n; i++) place(i);
        }
    }

    // Compare lines by time, not curvature alone. A lower-curvature arc
    // isn't worth taking if the car can't accelerate enough to exploit it.
    private void plan() {
        int s = Math.max(1, (int)Math.round(4 / ds));
        for (int i = 0; i < n; i++) {
            int b = w(i + 1);
            len[i] = Math.max(0.001, Math.hypot(x[b] - x[i], y[b] - y[i]));
            curv[i] = bend(w(i - s), i, w(i + s));
            v2[i] = Math.min(56 * 56, 23.1 / Math.max(0.001, Math.abs(curv[i])));
        }
        for (int pass = 0; pass < 2; pass++) {
            for (int i = n - 1; i >= 0; i--) {
                double next = v2[w(i + 1)];
                double decel = 25.8 + 0.005 * next;
                v2[i] = Math.min(v2[i], next + 2 * decel * len[i]);
            }
        }
    }

    private double estimate() {
        plan();
        double u2 = 0, time = 0;
        for (int i = 0; i < n; i++) {
            double accel = (i * ds < 65 ? 23.6 : 14.6) - 0.0071 * u2;
            double next = Math.min(v2[w(i + 1)], Math.max(1, u2 + 2 * accel * len[i]));
            time += 2 * len[i] / (Math.sqrt(next) + Math.sqrt(u2));
            u2 = next;
        }
        return time;
    }

    public void init(TrackInfo map) {
        n = map.sampleCount();
        ds = map.length() / n;
        double half = map.roadWidth() * 0.5;
        limit = Math.max(0, Math.min(half * 0.77, half - 1.7));
        cx = map.xs();
        cy = map.ys();
        roadK = map.curvatures();
        nx = new double[n];
        ny = new double[n];
        off = new double[n];
        x = new double[n];
        y = new double[n];
        curv = new double[n];
        len = new double[n];
        v2 = new double[n];
        cover = 0;
        for (int i = 0; i < n; i++) {
            nx[i] = -Math.sin(map.heading(i));
            ny[i] = Math.cos(map.heading(i));
            place(i);
        }

        for (int s = 16; s >= 1; s /= 2) {
            for (int p = 0; p < 60; p++) {
                for (int t = 0; t < n; t++) {
                    int i = (p & 1) == 0 ? t : n - 1 - t;
                    int a = w(i - s), b = w(i + s);
                    double dx = x[b] - x[a], dy = y[b] - y[a];
                    double den = nx[i] * dy - ny[i] * dx;
                    if (Math.abs(den) < 0.45 * Math.hypot(dx, dy) + 1e-8) continue;
                    double goal = ((x[a] - cx[i]) * dy - (y[a] - cy[i]) * dx) / den;
                    off[i] += 0.52 * (clip(goal, -limit, limit) - off[i]);
                    place(i);
                }
            }
        }
        for (int s = 12; s >= 1; s /= 2) relax(s, 65, 0.475);
        double bestTime = estimate();
        double[] best = off.clone();
        for (int trial = 0; trial < 2; trial++) {
            // Longer spans let the line leave the inside earlier to set
            // up the following corner of an esses or hairpin sequence.
            double weight = trial == 0 ? 0.495 : 0.506;
            for (int s = 32; s >= 1; s /= 2) relax(s, 40, weight);
            double time = estimate();
            if (time < bestTime) {
                bestTime = time;
                best = off.clone();
            }
        }
        off = best;
        for (int i = 0; i < n; i++) place(i);
        plan();
    }

    private double profile(double index) {
        int k = (int)Math.floor(index);
        int a = w(k);
        return v2[a] + (index - k) * (v2[w(k + 1)] - v2[a]);
    }

    public Controls decide(Observation o) {
        if (!o.started()) return new Controls(0, 0, 0, 0);
        double v = Math.max(0, o.forwardSpeed());
        double idx = o.trackS() / ds;
        int base = (int)Math.floor(idx), i = w(base);
        double frac = idx - base;

        boolean chased = false, alongside = false;
        for (int j = 0; j < o.otherCount(); j++) {
            if (o.otherGap(j) < 0 && o.otherGap(j) >= -15 && o.otherX(j) < -2.7)
                chased = true;
            if (Math.abs(o.otherX(j)) < 2.7 && Math.abs(o.otherGap(j)) < 5)
                alongside = true;
        }
        double wanted = 0;
        if (chased) {
            for (int m = 5; m <= 55; m += 3) {
                int b = w(i + (int)Math.round(m / ds));
                if (Math.abs(roadK[b]) > 0.008) {
                    wanted = Math.copySign(1, roadK[b]);
                    break;
                }
            }
        }
        if (!alongside) cover += clip(wanted - cover, -0.012, 0.012);

        double remain = clip(4.3 + 0.33 * v, 5, 21);
        double tx = x[i], ty = y[i];
        int b = i;
        for (int k = 0; k < n; k++) {
            int c = w(b + 1);
            double ob = cover * limit * 0.84 - Math.abs(cover) * off[b];
            double oc = cover * limit * 0.84 - Math.abs(cover) * off[c];
            double ax = x[b] + nx[b] * ob, ay = y[b] + ny[b] * ob;
            double dx = x[c] + nx[c] * oc - ax, dy = y[c] + ny[c] * oc - ay;
            double d = Math.max(0.001, Math.hypot(dx, dy));
            if (k == 0) remain += frac * d;
            if (d >= remain) {
                tx = ax + dx * remain / d;
                ty = ay + dy * remain / d;
                break;
            }
            remain -= d;
            b = c;
        }

        double dx = tx - o.x(), dy = ty - o.y();
        double h = o.heading() + 0.82 * Math.atan2(o.lateralSpeed(), Math.max(4, v));
        double commandK = 2 * (dy * Math.cos(h) - dx * Math.sin(h))
                        / Math.max(4, dx * dx + dy * dy);
        double maxYaw = Math.max(0.14, Math.min(2.6, Math.min(v / 5.5, 25.76 / Math.max(1, v))));
        double yaw = commandK * Math.max(4, v);
        double steer = clip((yaw + 0.14 * (yaw - o.yawRate())) / maxYaw, -1, 1);

        double step = clip(len[i], 0.45 * ds, 1.8 * ds);
        double q = idx + (0.4 + v * 0.048) / step;
        double now2 = profile(q);
        double target = Math.sqrt(now2);
        double feed = clip((profile(q + 2.5 / step) - now2) / 5, -38, 16);
        if (Math.abs(cover) > 0.02) {
            for (int j = 0; j < 10; j++) {
                double safe = Math.sqrt(18.5 / Math.max(0.001, Math.abs(o.aheadCurvature(j)))
                           + 38 * Math.max(0, Observation.aheadDistance(j) - 4));
                if (safe < target) {
                    target = safe;
                    feed = Math.min(feed, 0);
                }
            }
        }
        double excess = Math.abs(o.trackOffset()) - limit;
        double out = Math.sin(o.headingError()) * v + Math.cos(o.headingError()) * o.lateralSpeed();
        if (excess > 0.35 && o.trackOffset() * out > 0) {
            target *= clip(1 - excess * 0.12, 0.65, 1);
            feed = Math.min(feed, 0);
        }
        if (!o.onRoad()) {
            target = Math.min(target, 14);
            feed = 0;
        }

        double demand = 0.0071 * v * v + 0.4 + feed + 5.5 * (target - v);
        double boost = demand > 20 && Math.abs(steer) < 0.9 && o.onRoad()
                    && o.boostEnergy() > 0.012 ? 1 : 0;
        return new Controls(clip(demand / 15, 0, 1), clip(-demand / 30, 0, 1), steer, boost);
    }
}
