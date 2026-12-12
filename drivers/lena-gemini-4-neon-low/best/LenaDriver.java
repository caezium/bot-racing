import botracing.api.*;

public class LenaDriver implements Driver {
    private int n;
    private double spacing;
    private double halfWidth;
    private double maxOff;
    private double[] cx, cy, nx, ny;
    private double[] off, px, py, targetV;
    private double passBias;
    private int reverseTicks;

    @Override
    public void init(TrackInfo map) {
        n = map.sampleCount();
        spacing = Math.max(0.1, map.sampleSpacing());
        halfWidth = map.roadWidth() * 0.5;
        maxOff = Math.max(0.4, halfWidth - 0.72);
        cx = map.xs();
        cy = map.ys();
        double[] h = map.headings();
        nx = new double[n];
        ny = new double[n];
        off = new double[n];
        px = new double[n];
        py = new double[n];
        targetV = new double[n];

        for (int i = 0; i < n; i++) {
            nx[i] = -Math.sin(h[i]);
            ny[i] = Math.cos(h[i]);
            px[i] = cx[i];
            py[i] = cy[i];
        }

        // Smooth racing line via iterative elastic relaxation
        double[] nextOff = new double[n];
        for (int iter = 0; iter < 180; iter++) {
            for (int i = 0; i < n; i++) {
                int p = (i - 1 + n) % n;
                int q = (i + 1) % n;
                double mx = 0.5 * (px[p] + px[q]) - cx[i];
                double my = 0.5 * (py[p] + py[q]) - cy[i];
                double proj = mx * nx[i] + my * ny[i];
                nextOff[i] = clamp(off[i] + 0.75 * (proj - off[i]), -maxOff, maxOff);
            }
            for (int i = 0; i < n; i++) {
                off[i] = nextOff[i];
                px[i] = cx[i] + nx[i] * off[i];
                py[i] = cy[i] + ny[i] * off[i];
            }
        }

        // Curvature-based corner speed limits
        int step = Math.max(2, (int) Math.round(4.5 / spacing));
        for (int i = 0; i < n; i++) {
            int p = (i - step + n) % n;
            int q = (i + step) % n;
            double ax = px[i] - px[p], ay = py[i] - py[p];
            double bx = px[q] - px[i], by = py[q] - py[i];
            double cx2 = px[q] - px[p], cy2 = py[q] - py[p];
            double area2 = Math.abs(ax * by - ay * bx);
            double denom = Math.hypot(ax, ay) * Math.hypot(bx, by) * Math.hypot(cx2, cy2);
            double k = denom > 1e-6 ? (2.0 * area2) / denom : 0.0;
            double grip = 22.8;
            targetV[i] = Math.min(56.0, Math.sqrt(grip / Math.max(k, 1e-4)));
        }

        // Backward braking passes including aerodynamic drag
        for (int pass = 0; pass < 3; pass++) {
            for (int i = n - 1; i >= 0; i--) {
                int q = (i + 1) % n;
                double ds = Math.hypot(px[q] - px[i], py[q] - py[i]);
                double vq = targetV[q];
                double decel = 28.5 + 0.0068 * vq * vq;
                double vBrake = Math.sqrt(vq * vq + 2.0 * decel * ds);
                if (vBrake < targetV[i]) targetV[i] = vBrake;
            }
        }
    }

    @Override
    public Controls decide(Observation obs) {
        if (!obs.started() || n == 0) return new Controls(0, 0, 0, 0);

        double u = obs.forwardSpeed();
        double speed = Math.max(0.0, u);
        int idx = ((int) Math.floor(obs.trackS() / spacing) % n + n) % n;

        // Wall-stuck recovery
        if (reverseTicks > 0) {
            reverseTicks--;
            double revSteer = obs.ray(0) > obs.ray(8) ? 0.7 : -0.7;
            return safeControls(0.0, 0.8, revSteer, 0.0);
        }
        if (u < 1.0 && obs.ray(4) < 3.5) {
            reverseTicks = 28;
            return safeControls(0.0, 0.8, obs.ray(0) > obs.ray(8) ? 0.7 : -0.7, 0.0);
        }

        // Traffic awareness & side-ray passing space selection
        double desiredPass = 0.0;
        double trafficCap = 60.0;
        double leftSpace = Math.min(obs.ray(0), Math.min(obs.ray(1), obs.ray(2)));
        double rightSpace = Math.min(obs.ray(8), Math.min(obs.ray(7), obs.ray(6)));

        for (int i = 0; i < obs.otherCount(); i++) {
            double ox = obs.otherX(i);
            double oy = obs.otherY(i);
            if (ox < -1.5 || ox > 28.0) continue;
            double relVx = obs.otherVx(i);
            double ttc = relVx < -0.5 ? clamp(ox / (-relVx), 0.0, 0.8) : 0.35;
            double predY = oy + obs.otherVy(i) * ttc;

            if (ox > 0.0 && Math.abs(predY) < 3.4) {
                double goLeftRoom = Math.min(leftSpace, halfWidth + obs.trackOffset() - 1.3);
                double goRightRoom = Math.min(rightSpace, halfWidth - obs.trackOffset() - 1.3);
                double side;
                if (predY > 0.4 && goLeftRoom > 2.5) side = -1.0;
                else if (predY < -0.4 && goRightRoom > 2.5) side = 1.0;
                else side = goLeftRoom >= goRightRoom ? -1.0 : 1.0;

                double weight = clamp(1.0 - ox / 28.0, 0.25, 1.0);
                desiredPass = side * Math.min(3.5, (3.5 - Math.abs(predY)) * weight + 1.4);

                if (ox < 8.0 && Math.abs(oy) < 2.5 && relVx < -0.5) {
                    trafficCap = Math.min(trafficCap, Math.max(4.0, u + relVx - 1.0));
                }
                break;
            }
        }
        passBias += clamp(desiredPass - passBias, -0.22, 0.22);

        // Lookahead target on racing line + passing offset
        double ld = clamp(5.0 + speed * 0.33, 5.0, 20.5);
        int lookSteps = Math.max(1, (int) Math.round(ld / spacing));
        int tIdx = (idx + lookSteps) % n;
        double effOff = obs.onRoad() ? clamp(off[tIdx] + passBias, -maxOff, maxOff) : 0.0;
        double tx = cx[tIdx] + nx[tIdx] * effOff;
        double ty = cy[tIdx] + ny[tIdx] * effOff;

        double dx = tx - obs.x();
        double dy = ty - obs.y();
        double ch = Math.cos(obs.heading()), sh = Math.sin(obs.heading());
        double localX = dx * ch + dy * sh;
        double localY = -dx * sh + dy * ch;
        double alpha = Math.atan2(localY, Math.max(1.0, localX));

        double steerGain = obs.onRoad() ? 2.35 : 1.7;
        double steer = clamp(alpha * steerGain - obs.yawRate() * 0.13 - obs.lateralSpeed() * 0.012, -1.0, 1.0);

        // Speed target from precomputed profile
        double vTarget = trafficCap;
        int checkAhead = Math.max(2, (int) Math.round(2.5 / spacing));
        for (int k = 0; k <= checkAhead; k++) {
            vTarget = Math.min(vTarget, targetV[(idx + k) % n]);
        }
        if (!obs.onRoad()) vTarget = Math.min(vTarget, 19.0);
        if (Math.abs(obs.lateralSpeed()) > 5.5) vTarget = Math.min(vTarget, speed * 0.96);

        double throttle = 0.0;
        double brake = 0.0;
        if (u < vTarget) {
            throttle = clamp((vTarget - u) / 1.2, 0.0, 1.0);
        } else if (u > vTarget + 0.35) {
            brake = clamp((u - vTarget) / 2.2, 0.0, 1.0);
        }

        double boost = 0.0;
        if (obs.onRoad() && obs.boostEnergy() > 0.05 && throttle > 0.9
                && Math.abs(steer) < 0.28 && vTarget > u + 1.5 && trafficCap > 50.0) {
            boost = 1.0;
        }

        return safeControls(throttle, brake, steer, boost);
    }

    private static Controls safeControls(double t, double b, double s, double bo) {
        return new Controls(clamp(t, 0.0, 1.0), clamp(b, 0.0, 1.0), clamp(s, -1.0, 1.0), clamp(bo, 0.0, 1.0));
    }

    private static double clamp(double v, double lo, double hi) {
        if (Double.isNaN(v) || Double.isInfinite(v)) return 0.0;
        return v < lo ? lo : (v > hi ? hi : v);
    }
}
