import botracing.api.*;

public class LateBrakerDriverAstra62 implements Driver {
    private int n, h;
    private double ds, half, room, passOffset;
    private double[] cx, cy, nx, ny, off, x, y;
    private double[] curvature, step, limit, speed2, saved, window;

    private static double clamp(double v, double lo, double hi) {
        return Double.isFinite(v) ? Math.max(lo, Math.min(hi, v)) : 0;
    }

    private int wrap(int i) {
        if (i >= 0 && i < n) return i;
        i %= n;
        return i < 0 ? i + n : i;
    }

    private int index(double s) {
        return wrap((int)Math.floor(s / ds + 0.5));
    }

    private void set(int i, double value) {
        off[i] = clamp(value, -room, room);
        x[i] = cx[i] + nx[i] * off[i];
        y[i] = cy[i] + ny[i] * off[i];
    }

    private double bend(int a, int i, int b) {
        double ax = x[i] - x[a], ay = y[i] - y[a];
        double bx = x[b] - x[i], by = y[b] - y[i];
        double dx = ax + bx, dy = ay + by;
        double den = Math.sqrt((ax * ax + ay * ay) * (bx * bx + by * by)
                             * (dx * dx + dy * dy));
        return 2 * (ax * by - ay * bx) / Math.max(0.001, den);
    }

    private void geometry(int i) {
        int b = wrap(i + 1);
        double dx = x[b] - x[i], dy = y[b] - y[i];
        step[i] = Math.sqrt(dx * dx + dy * dy);
        curvature[i] = bend(wrap(i - h), i, wrap(i + h));
        limit[i] = Math.min(3136, 23.85 / Math.max(0.001, Math.abs(curvature[i])));
    }

    // Estimate flying-lap time. A shorter path is only better if the
    // resulting braking zone and acceleration out of it are also affordable.
    private double timeEstimate() {
        double q = limit[0];
        for (int lap = 0; lap < 2; ++lap) {
            for (int i = n - 1; i >= 0; --i) {
                q = Math.min(limit[i], q + (57 + 0.012 * q) * step[i]);
                speed2[i] = q;
            }
        }
        q = speed2[0];
        double cost = 0;
        for (int lap = 0; lap < 2; ++lap) {
            for (int i = 0; i < n; ++i) {
                int b = i + 1 == n ? 0 : i + 1;
                double next = Math.min(speed2[b],
                    q + 2 * Math.max(0, 17.4 - 0.0071 * q) * step[i]);
                if (lap == 1)
                    cost += step[i] / Math.sqrt(Math.max(1, 0.5 * (q + next)));
                q = next;
            }
        }
        return cost;
    }

    private void refresh(int mid, int r) {
        for (int j = -r - h; j <= r + h; ++j) geometry(wrap(mid + j));
    }

    private void trial(int mid, int r, double amount) {
        for (int j = -r; j <= r; ++j) {
            double old = saved[j + r];
            double space = amount > 0 ? room - old : room + old;
            set(wrap(mid + j), old + amount * space * window[j + r]);
        }
        refresh(mid, r);
    }

    private void improveLine() {
        double best = timeEstimate();
        for (int stage = 0; stage < 5; ++stage) {
            int r = Math.min((n - 1) / 2, Math.max(3,
                (int)Math.round((stage == 0 ? 47 : stage == 1 ? 34 :
                                stage == 2 ? 25 : stage == 3 ? 19 : 15) / ds)));
            double amount = stage < 2 ? 0.48 : stage < 4 ? 0.29 : 0.16;
            saved = new double[2 * r + 1];
            window = new double[saved.length];
            for (int j = -r; j <= r; ++j) {
                double w = 0.5 + 0.5 * Math.cos(Math.PI * j / Math.max(1, r));
                window[r + j] = w * w;
            }
            int stride = Math.max(1, r * 2 / 3);
            for (int m = stride / 3; m < n; m += stride) {
                int mid = (stage & 1) == 0 ? m : n - 1 - m;
                for (int j = -r; j <= r; ++j)
                    saved[r + j] = off[wrap(mid + j)];
                trial(mid, r, amount);
                double plus = timeEstimate();
                trial(mid, r, -amount);
                double minus = timeEstimate();
                if (minus < best && minus <= plus) {
                    best = minus;
                } else if (plus < best) {
                    trial(mid, r, amount);
                    best = plus;
                } else {
                    trial(mid, r, 0);
                }
            }
        }
    }

    public void init(TrackInfo map) {
        n = map.sampleCount();
        ds = map.length() / n;
        half = map.roadWidth() * 0.5;
        room = Math.max(0, half - 1.55);
        cx = map.xs();
        cy = map.ys();
        x = cx.clone();
        y = cy.clone();
        nx = new double[n];
        ny = new double[n];
        off = new double[n];
        curvature = new double[n];
        step = new double[n];
        limit = new double[n];
        speed2 = new double[n];
        for (int i = 0; i < n; ++i) {
            nx[i] = -Math.sin(map.heading(i));
            ny[i] = Math.cos(map.heading(i));
        }

        for (int scale = 16; scale >= 2; scale /= 2) {
            int d = Math.max(1, (int)Math.round(scale / ds));
            for (int sweep = 0; sweep < 30; ++sweep) {
                for (int j = 0; j < n; ++j) {
                    int i = (sweep & 1) == 0 ? j : n - 1 - j;
                    int a = wrap(i - d), b = wrap(i + d);
                    double dx = 0.5 * (x[a] + x[b]) - x[i];
                    double dy = 0.5 * (y[a] + y[b]) - y[i];
                    set(i, off[i] + 0.85 * (dx * nx[i] + dy * ny[i]));
                }
            }
        }
        for (int scale = 12; scale >= 1; scale /= 2) {
            int d = Math.max(1, (int)Math.round(scale / ds));
            for (int sweep = 0; sweep < 55; ++sweep) {
                for (int i = 0; i < n; ++i)
                    curvature[i] = bend(wrap(i - d), i, wrap(i + d));
                for (int i = 0; i < n; ++i) {
                    int a = wrap(i - d), b = wrap(i + d);
                    double dx = x[b] - x[a], dy = y[b] - y[a];
                    double diff = curvature[i] - 0.485 * (curvature[a] + curvature[b]);
                    set(i, off[i] + clamp(diff * (dx * dx + dy * dy) * 0.035,
                                          -0.42, 0.42));
                }
            }
        }
        h = Math.max(1, (int)Math.round(4.6 / ds));
        for (int i = 0; i < n; ++i) geometry(i);
        improveLine();

        // Runtime envelope has no modeled engine cap: use all available
        // thrust up to the actual braking point.
        for (int i = 0; i < n; ++i) speed2[i] = limit[i];
        for (int j = 2 * n - 1; j >= 0; --j) {
            int i = j % n, b = wrap(i + 1);
            speed2[i] = Math.min(speed2[i],
                speed2[b] + (57.6 + 0.013 * speed2[b]) * step[i]);
        }
        passOffset = 0;
    }

    public Controls decide(Observation o) {
        if (!o.started()) return new Controls(0, 0, 0, 0);
        double s = o.trackS(), v = Math.max(0, o.forwardSpeed());
        int here = index(s);
        double look = clamp(4.6 + 0.33 * v, 5, 21);
        double u = (s + look) / ds;
        int aim = wrap((int)Math.floor(u)), next = wrap(aim + 1);
        double t = u - Math.floor(u);
        double pass = 0;
        for (int i = 0; i < o.otherCount(); ++i) {
            double gap = o.otherX(i), side = o.otherY(i);
            if (gap > -1.4 && gap < 23 && Math.abs(side) < 4.1) {
                double turn = curvature[index(s + 17)];
                double dir = Math.abs(turn) > 0.005 ? Math.signum(turn)
                                                     : (side >= 0 ? -1 : 1);
                double err = o.headingError();
                double other = o.trackOffset() + side * Math.cos(err) + gap * Math.sin(err);
                if (dir * other + 3.3 > room) dir = -dir;
                pass = clamp(other + dir * 3.3, -room, room) - off[aim];
                break;
            }
        }
        passOffset += clamp(pass - passOffset, -0.10, 0.10);
        double shift = clamp(off[aim] + passOffset, -room, room) - off[aim];
        double px = x[aim] + t * (x[next] - x[aim]) + nx[aim] * shift - o.x();
        double py = y[aim] + t * (y[next] - y[aim]) + ny[aim] * shift - o.y();
        double angle = o.heading() + 0.65 * Math.atan2(o.lateralSpeed(), Math.max(5, v));
        double right = -Math.sin(angle) * px + Math.cos(angle) * py;
        double k = 2 * right / Math.max(4, px * px + py * py);
        double yawMax = Math.max(0.25, Math.min(2.6, Math.min(v / 5.5, 25.76 / Math.max(1, v))));
        double yaw = k * Math.max(4, v);
        double steer = (yaw + 0.14 * (yaw - o.yawRate())) / yawMax;
        if (px * Math.cos(angle) + py * Math.sin(angle) < 0)
            steer = right >= 0 ? 1 : -1;

        double p = (s + 0.060 * v) / ds;
        int a = wrap((int)Math.floor(p)), b = wrap(a + 1), c = wrap(b + 1);
        double target = Math.sqrt(speed2[a] + (p - Math.floor(p)) * (speed2[b] - speed2[a]));
        double feed = clamp((speed2[c] - speed2[a]) /
                            Math.max(0.1, 2 * (step[a] + step[b])), -46, 21);
        if (Math.abs(o.trackOffset() - off[here]) > 3.2)
            target = Math.min(target, Math.sqrt(22 / Math.max(0.012, Math.abs(k))));
        if (!o.onRoad() || Math.abs(o.headingError()) > 0.88) {
            target = Math.min(target, 16);
            feed = 0;
        }
        if (Math.abs(passOffset) > 1) target *= 0.96;
        double accel = 0.4 + 0.0071 * v * v + 0.89 * feed + 7 * (target - v);
        double boost = o.onRoad() && o.boostEnergy() > 0 && Math.abs(steer) < 0.98
                     && target > v + 0.25 ? clamp((accel - 15) / 9, 0, 1) : 0;
        return new Controls(clamp(accel / 15, 0, 1), clamp(-accel / 30, 0, 1),
                            clamp(steer, -1, 1), clamp(boost, 0, 1));
    }
}
