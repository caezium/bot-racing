import botracing.api.*;

public class OscarDriver implements Driver {
    private int n;
    private double spacing;
    private double halfWidth;
    private double[] rx, ry, ch, rCurv, vTarget, lineOffset;
    private double passBias = 0.0;
    private int stuckTicks = 0;

    @Override
    public void init(TrackInfo map) {
        n = map.sampleCount();
        spacing = map.sampleSpacing();
        halfWidth = map.roadWidth() * 0.5;

        double[] cx = map.xs();
        double[] cy = map.ys();
        ch = map.headings();
        double[] nx = new double[n];
        double[] ny = new double[n];
        for (int i = 0; i < n; i++) {
            nx[i] = -Math.sin(ch[i]);
            ny[i] = Math.cos(ch[i]);
        }

        // Keep an asphalt safety margin so corner exits and S-bends never clip grass
        double maxOff = Math.max(0.5, halfWidth - 1.85);
        lineOffset = new double[n];
        rx = new double[n];
        ry = new double[n];
        for (int i = 0; i < n; i++) {
            rx[i] = cx[i];
            ry[i] = cy[i];
        }

        // Wide elastic path smoothing to open corner radii and chicanes smoothly
        double[] nextOff = new double[n];
        for (int iter = 0; iter < 240; iter++) {
            for (int i = 0; i < n; i++) {
                int p2 = (i - 5 + n) % n, p1 = (i - 2 + n) % n;
                int n1 = (i + 2) % n, n2 = (i + 5) % n;
                double mx = 0.16 * rx[p2] + 0.34 * rx[p1] + 0.34 * rx[n1] + 0.16 * rx[n2];
                double my = 0.16 * ry[p2] + 0.34 * ry[p1] + 0.34 * ry[n1] + 0.16 * ry[n2];
                double off = (mx - cx[i]) * nx[i] + (my - cy[i]) * ny[i];
                nextOff[i] = clamp(off, -maxOff, maxOff);
            }
            for (int i = 0; i < n; i++) {
                lineOffset[i] = 0.75 * nextOff[i] + 0.25 * lineOffset[i];
                rx[i] = cx[i] + nx[i] * lineOffset[i];
                ry[i] = cy[i] + ny[i] * lineOffset[i];
            }
        }

        // Multi-scale racing-line curvature (catches both tight hairpins and fast S-transitions)
        rCurv = new double[n];
        vTarget = new double[n];
        int wShort = Math.max(2, (int) Math.round(3.0 / Math.max(0.2, spacing)));
        int wLong = Math.max(4, (int) Math.round(7.5 / Math.max(0.2, spacing)));
        for (int i = 0; i < n; i++) {
            double k1 = chordCurvature(i, wShort);
            double k2 = chordCurvature(i, wLong);
            rCurv[i] = (Math.abs(k1) > Math.abs(k2)) ? (0.75 * k1 + 0.25 * k2) : k2;
        }

        // Corner speed profile accounting for steering-rate lag in direction changes
        int transStep = Math.max(3, (int) Math.round(11.0 / Math.max(0.2, spacing)));
        for (int i = 0; i < n; i++) {
            double maxK = Math.abs(rCurv[i]);
            for (int d = -5; d <= 7; d++) {
                maxK = Math.max(maxK, 0.96 * Math.abs(rCurv[(i + d + n) % n]));
            }
            double dk = Math.abs(rCurv[(i + transStep) % n] - rCurv[(i - transStep + n) % n]);
            double effectiveK = maxK + 0.22 * dk;
            // Effective grip budget: tighter bends get higher relative grip than fast sweepers
            double latGrip = (effectiveK > 0.032) ? 21.4 : 19.6;
            vTarget[i] = clamp(Math.sqrt(latGrip / Math.max(effectiveK, 1e-4)), 7.0, 58.0);
        }

        // Backward braking integration along actual racing-line arc length
        for (int pass = 0; pass < 3; pass++) {
            for (int i = n - 1; i >= 0; i--) {
                int next = (i + 1) % n;
                double ds = Math.hypot(rx[next] - rx[i], ry[next] - ry[i]);
                double latUsed = Math.min(20.0, vTarget[next] * vTarget[next] * Math.abs(rCurv[i]));
                double decel = 23.0 - 0.35 * latUsed + 0.0045 * vTarget[next] * vTarget[next];
                decel = clamp(decel, 14.5, 26.5);
                double vAllow = Math.sqrt(vTarget[next] * vTarget[next] + 2.0 * decel * ds);
                if (vAllow < vTarget[i]) vTarget[i] = vAllow;
            }
        }
    }

    private double chordCurvature(int i, int w) {
        int im = (i - w + n) % n, ip = (i + w) % n;
        double x1 = rx[i] - rx[im], y1 = ry[i] - ry[im];
        double x2 = rx[ip] - rx[i], y2 = ry[ip] - ry[i];
        double d = Math.hypot(x1, y1) * Math.hypot(x2, y2) * Math.hypot(rx[ip] - rx[im], ry[ip] - ry[im]);
        return (d > 1e-6) ? (2.0 * (x1 * y2 - y1 * x2)) / d : 0.0;
    }

    @Override
    public Controls decide(Observation obs) {
        if (!obs.started()) {
            passBias = 0.0;
            stuckTicks = 0;
            return new Controls(1.0, 0.0, 0.0, 0.0);
        }

        double fwd = obs.forwardSpeed();
        int idx = ((int) Math.round(obs.trackS() / Math.max(1e-3, spacing))) % n;
        if (idx < 0) idx += n;

        double desiredPass = computePassingShift(obs, idx);
        passBias += clamp(desiredPass - passBias, -0.08, 0.08);

        // Tighter pure-pursuit + curvature feedforward prevents cutting chords or running wide
        double lookDist = clamp(4.2 + 0.27 * Math.max(0.0, fwd), 4.2, 14.5);
        int lookSteps = Math.max(2, (int) Math.round(lookDist / Math.max(0.2, spacing)));
        int tIdx = (idx + lookSteps) % n;

        double safeEdge = Math.max(0.4, halfWidth - 1.50);
        double targetOff = clamp(lineOffset[tIdx] + passBias, -safeEdge, safeEdge);
        double extraOff = targetOff - lineOffset[tIdx];
        double tx = rx[tIdx] - Math.sin(ch[tIdx]) * extraOff;
        double ty = ry[tIdx] + Math.cos(ch[tIdx]) * extraOff;

        double dx = tx - obs.x(), dy = ty - obs.y();
        double cosH = Math.cos(obs.heading()), sinH = Math.sin(obs.heading());
        double localX = dx * cosH + dy * sinH;
        double localY = -dx * sinH + dy * cosH;

        double chordSq = Math.max(4.0, localX * localX + localY * localY);
        double pursuitCurv = 2.0 * localY / chordSq;
        double blendCurv = 0.72 * pursuitCurv + 0.28 * rCurv[(idx + lookSteps / 2) % n];
        double reqYaw = blendCurv * Math.max(4.5, fwd);
        double maxYawRate = Math.min(Math.max(1.0, Math.abs(fwd)) / 5.5,
                Math.min(2.6, 25.76 / Math.max(Math.abs(fwd), 1.0)));
        double ffSteer = reqYaw / Math.max(0.35, maxYawRate);
        double angleSteer = Math.atan2(localY, Math.max(1.2, localX)) * 1.15;
        double damp = -0.07 * (obs.yawRate() - reqYaw) - 0.022 * obs.lateralSpeed();

        // Proactive diagonal ray guard before leaving asphalt
        double edgeGuard = 0.0;
        double leftClear = Math.min(obs.ray(1) * 0.85, obs.ray(2) * 0.62);
        double rightClear = Math.min(obs.ray(7) * 0.85, obs.ray(6) * 0.62);
        if (leftClear < 2.6) edgeGuard += (2.6 - leftClear) * 0.24;
        if (rightClear < 2.6) edgeGuard -= (2.6 - rightClear) * 0.24;

        double steer = clamp(ffSteer + angleSteer + damp + edgeGuard, -1.0, 1.0);

        // Speed target with braking lead time for 1-tick actuation + pedal response
        int lead = Math.max(2, (int) Math.round(Math.max(1.5, fwd * 0.09) / Math.max(0.2, spacing)));
        double targetSpeed = Math.min(vTarget[idx], Math.min(vTarget[(idx + 2) % n], vTarget[(idx + lead) % n]));
        if (!obs.onRoad()) targetSpeed = Math.min(targetSpeed, 22.0);
        if (Math.abs(passBias) > 1.3) targetSpeed *= 0.96;

        for (int i = 0; i < obs.otherCount(); i++) {
            double ox = obs.otherX(i), oy = obs.otherY(i);
            if (ox > 0.5 && ox < 12.0 && Math.abs(oy) < 2.2) {
                double closing = -obs.otherVx(i);
                if (closing > 0.0 && ox < 3.8 + closing * 0.42) {
                    targetSpeed = Math.min(targetSpeed, Math.max(6.0, obs.otherSpeed(i) - 1.2));
                }
            }
        }

        if (obs.speed() < 1.2 && Math.abs(obs.trackOffset()) > halfWidth) stuckTicks++;
        else stuckTicks = Math.max(0, stuckTicks - 2);
        if (stuckTicks > 50) {
            if (stuckTicks > 95) stuckTicks = 0;
            return new Controls(0.0, 1.0, clamp(-Math.signum(obs.headingError()) * 0.8, -1.0, 1.0), 0.0);
        }

        // Decisive braking & full-throttle corner exit modulation
        double err = targetSpeed - fwd;
        double slide = Math.abs(obs.lateralSpeed()) / Math.max(6.0, Math.abs(fwd));
        double throttle = 0.0, brake = 0.0;
        if (err >= -0.15) {
            throttle = (err > 1.1) ? 1.0 : clamp(0.35 + err * 0.60, 0.0, 1.0);
            if (slide > 0.20) throttle *= clamp(1.22 - slide * 1.9, 0.25, 1.0);
        } else {
            double over = -err;
            if (over > 0.25) brake = clamp((over - 0.15) * 0.48, 0.0, 1.0);
        }

        // Aggressive boost on straights and clean corner exits
        int aheadIdx = (idx + Math.max(4, (int) (26.0 / Math.max(0.2, spacing)))) % n;
        boolean cleanExit = Math.abs(rCurv[idx]) < 0.013 && Math.abs(rCurv[aheadIdx]) < 0.015;
        double boost = (obs.onRoad() && brake == 0.0 && throttle > 0.9 && Math.abs(steer) < 0.28
                && cleanExit && obs.boostEnergy() > 0.04 && err > 1.5) ? 1.0 : 0.0;

        return new Controls(clamp(throttle, 0.0, 1.0), clamp(brake, 0.0, 1.0),
                clamp(steer, -1.0, 1.0), clamp(boost, 0.0, 1.0));
    }

    private double computePassingShift(Observation obs, int idx) {
        double leftSpace = Math.min(obs.ray(0), obs.ray(1) * 0.85);
        double rightSpace = Math.min(obs.ray(8), obs.ray(7) * 0.85);
        double shift = 0.0;
        for (int i = 0; i < obs.otherCount(); i++) {
            double ox = obs.otherX(i), oy = obs.otherY(i);
            double px = ox + obs.otherVx(i) * 0.45;
            if (ox > -2.4 && ox < 22.0 && (px < 16.0 || ox < 12.0) && Math.abs(oy) < 4.2) {
                if (ox < 3.2 && Math.abs(oy) < 3.2) {
                    shift = (oy > 0.0) ? -2.4 : 2.4;
                } else if (obs.otherVx(i) < -0.4 || ox < 9.5) {
                    double nextK = obs.aheadCurvature(2);
                    double lScore = leftSpace - (oy < 0 ? 3.2 : 0.0) - (nextK < -0.01 ? 1.4 : 0.0);
                    double rScore = rightSpace - (oy > 0 ? 3.2 : 0.0) - (nextK > 0.01 ? 1.4 : 0.0);
                    shift = (rScore > lScore) ? 2.5 : -2.5;
                }
                break;
            }
        }
        double maxOff = Math.max(0.0, halfWidth - 1.55);
        return clamp(lineOffset[idx] + shift, -maxOff, maxOff) - lineOffset[idx];
    }

    private static double clamp(double v, double lo, double hi) {
        if (v != v) return lo;
        return v < lo ? lo : (v > hi ? hi : v);
    }
}
