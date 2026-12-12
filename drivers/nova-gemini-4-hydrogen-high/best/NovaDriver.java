import botracing.api.*;

public class NovaDriver implements Driver {
    private int n, stuckTicks, reverseTicks;
    private double spacing, halfWidth, maxW, defendBlend;
    private double[] x0, y0, nx, ny, px, py, w, vMax, kTrack;

    public void init(TrackInfo map) {
        n = map.sampleCount();
        spacing = map.sampleSpacing();
        halfWidth = map.roadWidth() * 0.5;
        maxW = Math.max(0.3, halfWidth - 0.85);
        x0 = new double[n];
        y0 = new double[n];
        nx = new double[n];
        ny = new double[n];
        px = new double[n];
        py = new double[n];
        w = new double[n];
        vMax = new double[n];
        kTrack = new double[n];
        for (int i = 0; i < n; i++) {
            x0[i] = map.x(i);
            y0[i] = map.y(i);
            double h = map.heading(i);
            nx[i] = -Math.sin(h);
            ny[i] = Math.cos(h);
            px[i] = x0[i];
            py[i] = y0[i];
            kTrack[i] = map.curvature(i);
        }
        int[] steps = {8, 4, 2, 1};
        for (int s : steps) {
            for (int it = 0; it < 55; it++) {
                for (int i = 0; i < n; i++) {
                    int im1 = ((i - s) % n + n) % n;
                    int ip1 = (i + s) % n;
                    int im2 = ((i - 2 * s) % n + n) % n;
                    int ip2 = (i + 2 * s) % n;
                    double bx = (4.0 * (px[im1] + px[ip1]) - (px[im2] + px[ip2])) / 6.0;
                    double by = (4.0 * (py[im1] + py[ip1]) - (py[im2] + py[ip2])) / 6.0;
                    double tx = 0.78 * bx + 0.22 * 0.5 * (px[im1] + px[ip1]);
                    double ty = 0.78 * by + 0.22 * 0.5 * (py[im1] + py[ip1]);
                    double wt = (tx - x0[i]) * nx[i] + (ty - y0[i]) * ny[i];
                    w[i] = clamp(w[i] + 0.35 * (wt - w[i]), -maxW, maxW);
                    px[i] = x0[i] + w[i] * nx[i];
                    py[i] = y0[i] + w[i] * ny[i];
                }
            }
        }
        double[] ds = new double[n];
        int kSpan = Math.min(3, Math.max(1, n / 40));
        for (int i = 0; i < n; i++) {
            int ip = (i + 1) % n;
            int ia = (i - kSpan + n) % n;
            int ic = (i + kSpan) % n;
            ds[i] = Math.hypot(px[ip] - px[i], py[ip] - py[i]);
            double abx = px[i] - px[ia], aby = py[i] - py[ia];
            double bcx = px[ic] - px[i], bcy = py[ic] - py[i];
            double acx = px[ic] - px[ia], acy = py[ic] - py[ia];
            double den = Math.hypot(abx, aby) * Math.hypot(bcx, bcy) * Math.hypot(acx, acy);
            double kappa = 2.0 * (abx * acy - aby * acx) / Math.max(den, 1e-6);
            vMax[i] = Math.min(56.0, Math.sqrt(21.5 / Math.max(Math.abs(kappa), 1e-5)));
        }
        for (int pass = 0; pass < 2; pass++) {
            for (int i = n - 1; i >= 0; i--) {
                double vn = vMax[(i + 1) % n];
                double d = 26.0 + 0.4 + 0.0071 * vn * vn;
                double vEst = Math.min(56.0, Math.sqrt(vn * vn + 2.0 * d * ds[i]));
                double vm = 0.5 * (vn + vEst);
                d = 26.0 + 0.4 + 0.0071 * vm * vm;
                vMax[i] = Math.min(vMax[i], Math.sqrt(vn * vn + 2.0 * d * ds[i]));
            }
        }
    }

    public Controls decide(Observation obs) {
        if (!obs.started()) {
            defendBlend = 0.0;
            stuckTicks = 0;
            reverseTicks = 0;
            return new Controls(0.0, 0.0, 0.0, 0.0);
        }
        double leftRoom = Math.min(obs.ray(0), obs.ray(1) * 0.866);
        double rightRoom = Math.min(obs.ray(8), obs.ray(7) * 0.866);
        double speed = Math.max(0.0, obs.forwardSpeed());
        if (obs.speed() < 1.2 && obs.ray(4) < 3.5) stuckTicks++;
        else stuckTicks = 0;
        if (stuckTicks > 40) {
            reverseTicks = 28;
            stuckTicks = 0;
        }
        if (reverseTicks > 0) {
            reverseTicks--;
            double revSteer = leftRoom > rightRoom ? 0.8 : -0.8;
            return new Controls(0.0, 1.0, clamp(revSteer, -1.0, 1.0), 0.0);
        }

        int base = ((int) Math.round(obs.trackS() / spacing) % n + n) % n;
        int idx = base;
        double bestD2 = Double.MAX_VALUE;
        for (int k = -3; k <= 3; k++) {
            int j = (base + k + n) % n;
            double dx = x0[j] - obs.x(), dy = y0[j] - obs.y();
            double d2 = dx * dx + dy * dy;
            if (d2 < bestD2) {
                bestD2 = d2;
                idx = j;
            }
        }

        double lookDist = clamp(5.5 + 0.30 * speed, 5.5, 22.0);
        double speedWin = Math.max(3.5, speed * 0.11);
        double boostWin = Math.max(28.0, speed * 1.45);
        int tgtIdx = idx;
        double vTarget = vMax[idx], minAheadV = vMax[idx], acc = 0.0;
        int maxSteps = Math.min(n - 1, (int) (boostWin / spacing) + 2);
        for (int k = 1; k <= maxSteps; k++) {
            int j = (idx + k) % n;
            acc += spacing;
            if (acc <= speedWin) vTarget = Math.min(vTarget, vMax[j]);
            if (acc <= lookDist) tgtIdx = j;
            if (acc <= boostWin) minAheadV = Math.min(minAheadV, vMax[j]);
        }

        boolean closeBehind = false;
        int others = obs.otherCount();
        for (int i = 0; i < others; i++) {
            double gap = obs.otherGap(i);
            if (gap < 0.0 && gap > -15.5) {
                closeBehind = true;
                break;
            }
        }
        double cornerCurv = 0.0;
        int cornerScan = Math.min(n - 1, (int) (85.0 / spacing));
        for (int k = 0; k <= cornerScan; k++) {
            double kc = kTrack[(idx + k) % n];
            if (Math.abs(kc) > 0.006) {
                cornerCurv = kc;
                break;
            }
            if (Math.abs(kc) > Math.abs(cornerCurv)) cornerCurv = kc;
        }
        if (Math.abs(cornerCurv) < 0.0035) closeBehind = false;
        defendBlend += clamp((closeBehind ? 1.0 : 0.0) - defendBlend, -0.06, 0.08);
        double insideW = (cornerCurv >= 0.0 ? 1.0 : -1.0) * Math.min(maxW, halfWidth - 1.15);
        double tgtX = px[tgtIdx] + defendBlend * (x0[tgtIdx] + insideW * nx[tgtIdx] - px[tgtIdx]);
        double tgtY = py[tgtIdx] + defendBlend * (y0[tgtIdx] + insideW * ny[tgtIdx] - py[tgtIdx]);

        boolean onRoad = Math.abs(obs.trackOffset()) <= halfWidth;
        if (defendBlend > 0.05 || !onRoad) {
            double gripScale = onRoad ? 1.0 : 0.45;
            for (int i = 0; i < Observation.AHEAD_COUNT; i++) {
                double c = Math.abs(obs.aheadCurvature(i)) * (1.0 + 0.25 * defendBlend);
                double vc = Math.sqrt((21.0 * gripScale) / Math.max(c, 1e-5));
                double dec = 26.0 + 0.4 + 0.0071 * vc * vc;
                vTarget = Math.min(vTarget, Math.sqrt(vc * vc + 2.0 * dec * Observation.aheadDistance(i)));
            }
        }

        double dx = tgtX - obs.x(), dy = tgtY - obs.y();
        double ch = Math.cos(obs.heading()), sh = Math.sin(obs.heading());
        double tx = dx * ch + dy * sh;
        double ty = -dx * sh + dy * ch;

        double avoidShift = 0.0;
        boolean handledAhead = false;
        for (int i = 0; i < others; i++) {
            double ox = obs.otherX(i), oy = obs.otherY(i);
            double closing = -obs.otherVx(i);
            if (!handledAhead && ox > -0.5 && ox < 24.0 && (ox < 8.0 || (closing > 0.5 && ox / closing < 2.2))) {
                double predY = oy + obs.otherVy(i) * clamp(ox / Math.max(closing, 1.0), 0.0, 0.8);
                double lineY = ty * (ox / Math.max(tx, 1.0));
                if (Math.abs(predY - lineY) < 3.3 || Math.abs(oy) < 3.2) {
                    double leftClear = Math.min(leftRoom, obs.ray(2) * 0.60) + (oy - 3.3);
                    double rightClear = Math.min(rightRoom, obs.ray(6) * 0.60) - (oy + 3.3);
                    boolean canLeft = leftClear > 0.8 && obs.ray(2) > 4.0;
                    boolean canRight = rightClear > 0.8 && obs.ray(6) > 4.0;
                    if (canLeft && (!canRight || leftClear >= rightClear)) {
                        avoidShift += (oy - 3.4) - lineY;
                    } else if (canRight) {
                        avoidShift += (oy + 3.4) - lineY;
                    } else if (ox < 4.5 && Math.abs(oy) < 2.7 && closing > 1.0) {
                        vTarget = Math.min(vTarget, obs.otherSpeed(i) + 1.0);
                    }
                    handledAhead = true;
                }
            } else if (Math.abs(ox) <= 2.8 && Math.abs(oy) < 3.1) {
                avoidShift += oy > 0.0 ? -(3.2 - oy) : (3.2 + oy);
            }
        }
        double loShift = Math.min(0.0, -(leftRoom - 0.8));
        double hiShift = Math.max(0.0, rightRoom - 0.8);
        ty += clamp(avoidShift, loShift, hiShift);
        if (obs.trackOffset() > halfWidth - 0.4) ty -= (obs.trackOffset() - (halfWidth - 0.4)) * 1.4;
        else if (obs.trackOffset() < -(halfWidth - 0.4)) ty -= (obs.trackOffset() + (halfWidth - 0.4)) * 1.4;

        double steer;
        if (tx <= 0.2) {
            steer = ty >= 0.0 ? 1.0 : -1.0;
        } else {
            double kPP = 2.0 * ty / Math.max(tx * tx + ty * ty, 1.0);
            double grip = onRoad ? 23.0 : 23.0 * 0.45;
            double yawMax = Math.min(speed / 5.5, Math.min(2.6, 1.12 * grip / Math.max(speed, 1.0)));
            double slipDamp = -0.35 * obs.lateralSpeed() / Math.max(speed, 6.0);
            steer = (speed * kPP) / Math.max(yawMax, 0.15) + slipDamp;
        }
        steer = clamp(steer, -1.0, 1.0);
        double throttle = speed < vTarget ? clamp((vTarget - speed) * 0.6, 0.0, 1.0) : 0.0;
        double brake = (speed > vTarget + 0.35 && obs.forwardSpeed() > 3.0)
                ? clamp((speed - vTarget - 0.35) * 0.45, 0.0, 1.0) : 0.0;
        double boost = (throttle > 0.95 && brake == 0.0 && obs.boostEnergy() > 0.05
                && onRoad && Math.abs(steer) < 0.35 && Math.abs(obs.lateralSpeed()) < 2.0
                && (minAheadV >= 55.0 || minAheadV > speed + 3.0)) ? 1.0 : 0.0;
        return new Controls(throttle, brake, steer, boost);
    }

    private static double clamp(double v, double lo, double hi) {
        return !(v >= lo) ? lo : (v > hi ? hi : v);
    }
}
