import botracing.api.*;

public class OrbitDriver implements Driver {
    private int n;
    private double spacing;
    private double halfW;
    private double[] cx, cy, ch;
    private double[] off, rx, ry, ds, vProf;
    private double passOff;
    private int stuckTicks;

    @Override
    public void init(TrackInfo map) {
        n = map.sampleCount();
        spacing = map.sampleSpacing();
        halfW = map.roadWidth() * 0.5;
        cx = map.xs();
        cy = map.ys();
        ch = map.headings();
        off = new double[n];
        rx = new double[n];
        ry = new double[n];
        ds = new double[n];
        vProf = new double[n];

        double maxOff = Math.max(0.4, halfW - 0.95);
        int[] strides = {12, 6, 3, 1};
        int[] iters = {80, 70, 60, 50};
        for (int sIdx = 0; sIdx < strides.length; sIdx++) {
            int step = strides[sIdx];
            for (int iter = 0; iter < iters[sIdx]; iter++) {
                for (int i = 0; i < n; i++) {
                    rx[i] = cx[i] - Math.sin(ch[i]) * off[i];
                    ry[i] = cy[i] + Math.cos(ch[i]) * off[i];
                }
                for (int i = 0; i < n; i++) {
                    int p = (i - step + n) % n;
                    int q = (i + step) % n;
                    double mx = 0.5 * (rx[p] + rx[q]) - cx[i];
                    double my = 0.5 * (ry[p] + ry[q]) - cy[i];
                    double proj = -Math.sin(ch[i]) * mx + Math.cos(ch[i]) * my;
                    off[i] = clamp(off[i] + 0.45 * (proj - off[i]), -maxOff, maxOff);
                }
            }
        }
        for (int i = 0; i < n; i++) {
            rx[i] = cx[i] - Math.sin(ch[i]) * off[i];
            ry[i] = cy[i] + Math.cos(ch[i]) * off[i];
        }

        double[] k = new double[n];
        for (int i = 0; i < n; i++) {
            int p = (i - 1 + n) % n;
            int q = (i + 1) % n;
            double dx1 = rx[i] - rx[p], dy1 = ry[i] - ry[p];
            double dx2 = rx[q] - rx[i], dy2 = ry[q] - ry[i];
            double l1 = Math.hypot(dx1, dy1);
            double l2 = Math.hypot(dx2, dy2);
            ds[i] = Math.max(l2, 0.1);
            double dAng = wrapAngle(Math.atan2(dy2, dx2) - Math.atan2(dy1, dx1));
            k[i] = Math.abs(dAng) / Math.max(0.5 * (l1 + l2), 0.1);
        }

        for (int i = 0; i < n; i++) {
            int p = (i - 1 + n) % n;
            int q = (i + 1) % n;
            double ks = 0.25 * k[p] + 0.5 * k[i] + 0.25 * k[q];
            vProf[i] = Math.min(56.0, Math.sqrt(22.4 / Math.max(ks, 1e-4)));
        }

        for (int pass = 0; pass < 2; pass++) {
            for (int i = n - 1; i >= 0; i--) {
                int q = (i + 1) % n;
                double vq = vProf[q];
                double decel = 27.5 + 0.0071 * vq * vq + 0.4;
                double vMax = Math.sqrt(vq * vq + 2.0 * decel * ds[i]);
                if (vMax < vProf[i]) vProf[i] = vMax;
            }
        }
        passOff = 0.0;
        stuckTicks = 0;
    }

    @Override
    public Controls decide(Observation obs) {
        if (!obs.started()) return new Controls(1.0, 0.0, 0.0, 0.0);

        double u = obs.forwardSpeed();
        double speed = Math.max(0.0, u);
        if (speed < 1.2) stuckTicks++; else stuckTicks = 0;
        if (stuckTicks > 45) {
            double revSteer = obs.trackOffset() >= 0 ? 0.6 : -0.6;
            if (stuckTicks > 75) stuckTicks = 0;
            return safeControls(0.0, 0.9, revSteer, 0.0);
        }

        int idx = ((int) Math.round(obs.trackS() / spacing) % n + n) % n;
        double targetPass = 0.0;
        double trafficCap = 60.0;
        double leftSpace = Math.min(obs.ray(0), obs.ray(1));
        double rightSpace = Math.min(obs.ray(8), obs.ray(7));

        for (int i = 0; i < obs.otherCount(); i++) {
            double ox = obs.otherX(i);
            double oy = obs.otherY(i);
            double ovx = obs.otherVx(i);
            if (ox > 0.5 && ox < 26.0 && Math.abs(oy) < 3.6 && ovx < 2.5) {
                double dir;
                if (Math.abs(oy) < 0.8) {
                    dir = rightSpace >= leftSpace ? 1.0 : -1.0;
                } else {
                    dir = oy > 0 ? -1.0 : 1.0;
                    if (dir < 0 && leftSpace < 3.0 && rightSpace > 3.5) dir = 1.0;
                    if (dir > 0 && rightSpace < 3.0 && leftSpace > 3.5) dir = -1.0;
                }
                double mag = clamp((26.0 - ox) / 10.0, 0.4, 1.0) * 3.0;
                targetPass = dir * mag;
                if (ox < 6.0 && Math.abs(oy) < 2.3) {
                    trafficCap = Math.min(trafficCap, Math.max(5.0, obs.otherSpeed(i) - 0.5));
                }
                break;
            }
        }
        passOff += clamp(targetPass - passOff, -0.2, 0.2);

        double ld = clamp(6.0 + speed * 0.34, 6.0, 26.0);
        int tIdx = (idx + (int) Math.round(ld / spacing)) % n;
        double maxLat = Math.max(0.4, halfW - 0.85);
        double totalOff = clamp(off[tIdx] + passOff, -maxLat, maxLat);
        double tx = cx[tIdx] - Math.sin(ch[tIdx]) * totalOff;
        double ty = cy[tIdx] + Math.cos(ch[tIdx]) * totalOff;

        double dx = tx - obs.x();
        double dy = ty - obs.y();
        double cos = Math.cos(obs.heading());
        double sin = Math.sin(obs.heading());
        double lx = dx * cos + dy * sin;
        double ly = -dx * sin + dy * cos;

        double steer;
        if (lx <= 0.5) {
            steer = ly >= 0 ? 1.0 : -1.0;
        } else {
            double kappa = 2.0 * ly / Math.max(lx * lx + ly * ly, 1.0);
            double grip = obs.onRoad() ? 23.0 : 10.35;
            double maxYaw = Math.min(Math.min(Math.max(speed, 1.0) / 5.5, 2.6), 1.12 * grip / Math.max(speed, 1.0));
            double desiredYaw = Math.max(speed, 3.0) * kappa;
            steer = desiredYaw / Math.max(maxYaw, 0.25) - 0.05 * obs.lateralSpeed() / Math.max(speed, 5.0);
        }
        steer = clamp(steer, -1.0, 1.0);

        double vTarget = Math.min(vProf[idx], vProf[(idx + 2) % n]);
        vTarget = Math.min(vTarget, trafficCap);
        if (!obs.onRoad()) vTarget = Math.min(vTarget, 18.0);

        double err = vTarget - speed;
        double throttle = 0.0;
        double brake = 0.0;
        if (err >= -0.2) {
            throttle = clamp(0.65 + err * 0.8, 0.0, 1.0);
        } else {
            brake = clamp((-err - 0.2) * 0.45, 0.0, 1.0);
        }

        double boost = 0.0;
        double vAhead = vProf[(idx + 16) % n];
        if (obs.onRoad() && obs.boostEnergy() > 0.06 && throttle > 0.85 && brake == 0.0
                && Math.abs(steer) < 0.35 && vAhead > speed + 1.5) {
            boost = 1.0;
        }

        return safeControls(throttle, brake, steer, boost);
    }

    private static Controls safeControls(double t, double b, double s, double bo) {
        return new Controls(safeClamp(t, 0.0, 1.0), safeClamp(b, 0.0, 1.0),
                safeClamp(s, -1.0, 1.0), safeClamp(bo, 0.0, 1.0));
    }

    private static double safeClamp(double v, double lo, double hi) {
        if (Double.isNaN(v) || Double.isInfinite(v)) return 0.0;
        return clamp(v, lo, hi);
    }

    private static double clamp(double v, double lo, double hi) {
        return v < lo ? lo : (v > hi ? hi : v);
    }

    private static double wrapAngle(double a) {
        while (a > Math.PI) a -= 2.0 * Math.PI;
        while (a < -Math.PI) a += 2.0 * Math.PI;
        return a;
    }
}
