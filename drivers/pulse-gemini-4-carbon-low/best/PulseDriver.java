import botracing.api.*;

public class PulseDriver implements Driver {
    private int n;
    private double spacing;
    private double halfWidth;
    private double[] rx, ry, rHeading, rCurv, targetSpeed, lineOffset;

    @Override
    public void init(TrackInfo map) {
        n = map.sampleCount();
        spacing = Math.max(0.1, map.sampleSpacing());
        halfWidth = map.roadWidth() * 0.5;

        double[] cx = map.xs();
        double[] cy = map.ys();
        double[] ch = map.headings();
        double[] nx = new double[n];
        double[] ny = new double[n];
        for (int i = 0; i < n; i++) {
            nx[i] = -Math.sin(ch[i]);
            ny[i] = Math.cos(ch[i]);
        }

        // Smooth racing line within safe road margins so S-bends never clip grass
        rx = cx.clone();
        ry = cy.clone();
        lineOffset = new double[n];
        double maxOff = Math.max(0.5, halfWidth - 1.75);

        double[] tx = new double[n];
        double[] ty = new double[n];
        int passes = Math.min(280, Math.max(80, 240000 / Math.max(1, n)));
        for (int iter = 0; iter < passes; iter++) {
            for (int i = 0; i < n; i++) {
                int p2 = (i - 2 + n) % n, p1 = (i - 1 + n) % n;
                int n1 = (i + 1) % n, n2 = (i + 2) % n;
                double sx = 0.15 * rx[p2] + 0.35 * rx[p1] + 0.35 * rx[n1] + 0.15 * rx[n2];
                double sy = 0.15 * ry[p2] + 0.35 * ry[p1] + 0.35 * ry[n1] + 0.15 * ry[n2];
                double off = clamp((sx - cx[i]) * nx[i] + (sy - cy[i]) * ny[i], -maxOff, maxOff);
                lineOffset[i] = off;
                tx[i] = cx[i] + nx[i] * off;
                ty[i] = cy[i] + ny[i] * off;
            }
            double[] sxArr = rx; rx = tx; tx = sxArr;
            double[] syArr = ry; ry = ty; ty = syArr;
        }

        // Signed curvature and tangent heading along racing line
        rHeading = new double[n];
        rCurv = new double[n];
        int step = Math.max(2, (int) Math.round(3.5 / spacing));
        for (int i = 0; i < n; i++) {
            int p = (i - step + n) % n;
            int q = (i + step) % n;
            double dx1 = rx[i] - rx[p], dy1 = ry[i] - ry[p];
            double dx2 = rx[q] - rx[i], dy2 = ry[q] - ry[i];
            rHeading[i] = Math.atan2(ry[(i + 1) % n] - ry[i], rx[(i + 1) % n] - rx[i]);
            double da = wrapAngle(Math.atan2(dy2, dx2) - Math.atan2(dy1, dx1));
            double ds = 0.5 * (Math.hypot(dx1, dy1) + Math.hypot(dx2, dy2));
            rCurv[i] = da / Math.max(0.5, ds);
        }

        // Peak curvature over local window + S-bend transition penalty (fixes S6-S7 harbor & S2-S4 pine-esses)
        targetSpeed = new double[n];
        int win = Math.max(2, (int) Math.round(4.5 / spacing));
        int transStep = Math.max(3, (int) Math.round(14.0 / spacing));
        for (int i = 0; i < n; i++) {
            double kMax = Math.abs(rCurv[i]);
            for (int d = -win; d <= win; d++) {
                kMax = Math.max(kMax, Math.abs(rCurv[(i + d + n) % n]));
            }
            // Steering rate is 8/s: rapid curvature sign reversals require transient speed margin
            double dk = Math.abs(rCurv[(i + transStep) % n] - rCurv[(i - transStep + n) % n]);
            double grip = dk > 0.022 ? 18.8 : 20.8;
            targetSpeed[i] = kMax < 1e-4 ? 60.0 : Math.min(60.0, Math.sqrt(grip / kMax));
        }

        // Backward late-braking integration accounting for combined cornering + braking friction
        for (int pass = 0; pass < 2; pass++) {
            for (int i = n - 1; i >= 0; i--) {
                int next = (i + 1) % n;
                double ds = Math.hypot(rx[next] - rx[i], ry[next] - ry[i]);
                double vNext = targetSpeed[next];
                double latRatio = Math.min(0.85, (vNext * vNext * Math.abs(rCurv[i])) / 23.0);
                double decel = 25.5 * (1.0 - 0.32 * latRatio) + 0.0065 * vNext * vNext;
                double vAllow = Math.sqrt(vNext * vNext + 2.0 * decel * ds);
                if (vAllow < targetSpeed[i]) targetSpeed[i] = vAllow;
            }
        }
    }

    @Override
    public Controls decide(Observation obs) {
        if (!obs.started()) return new Controls(1.0, 0.0, 0.0, 0.0);

        double fwd = Math.max(0.0, obs.forwardSpeed());
        int idx = ((int) Math.round(obs.trackS() / spacing)) % n;
        if (idx < 0) idx += n;

        // Inside-dive overtaking & side-ray space selection
        double passShift = 0.0;
        double upcomingK = obs.aheadCurvature(4);
        for (int i = 0; i < obs.otherCount(); i++) {
            double ox = obs.otherX(i), oy = obs.otherY(i);
            if (ox > -1.8 && ox < 28.0 && Math.abs(oy) < 3.6 && obs.otherVx(i) < 3.5) {
                double leftSpace = Math.min(obs.ray(1), obs.ray(2));
                double rightSpace = Math.min(obs.ray(7), obs.ray(6));
                double inside = Math.abs(upcomingK) > 0.005 ? Math.signum(upcomingK) : (rightSpace > leftSpace ? 1.0 : -1.0);
                double dir = oy > 0.85 ? -1.0 : (oy < -0.85 ? 1.0 : inside);
                if (dir < 0 && leftSpace < 3.4 && rightSpace > 4.4) dir = 1.0;
                if (dir > 0 && rightSpace < 3.4 && leftSpace > 4.4) dir = -1.0;
                passShift = dir * 2.7 * clamp((28.0 - ox) / 20.0, 0.3, 1.0);
                break;
            }
        }

        // Responsive pure-pursuit + curvature feedforward steering
        double lookDist = clamp(4.5 + fwd * 0.27, 4.5, 17.5);
        int tIdx = (idx + Math.max(1, (int) Math.round(lookDist / spacing))) % n;
        double safeEdge = Math.max(1.0, halfWidth - 1.45);
        double shiftDelta = clamp(lineOffset[tIdx] + passShift, -safeEdge, safeEdge) - lineOffset[tIdx];
        double segH = rHeading[tIdx];
        double dx = (rx[tIdx] - Math.sin(segH) * shiftDelta) - obs.x();
        double dy = (ry[tIdx] + Math.cos(segH) * shiftDelta) - obs.y();

        double cosH = Math.cos(obs.heading()), sinH = Math.sin(obs.heading());
        double localX = dx * cosH + dy * sinH;
        double localY = -dx * sinH + dy * cosH;
        double ldSq = Math.max(4.0, localX * localX + localY * localY);
        double desiredCurv = 2.0 * localY / ldSq + 0.22 * rCurv[(idx + Math.max(1, (int) Math.round(fwd * 0.10 / spacing))) % n];

        double maxYaw = Math.min(Math.max(fwd, 2.0) / 5.5, Math.min(2.6, 25.76 / Math.max(fwd, 1.0)));
        double slip = fwd > 3.0 ? Math.atan2(obs.lateralSpeed(), fwd) : 0.0;
        double edgeGuard = 0.0;
        double margin = halfWidth - Math.abs(obs.trackOffset());
        if (margin < 2.2) edgeGuard = -Math.signum(obs.trackOffset()) * (2.2 - margin) * 0.26;
        if (obs.onRoad()) {
            if (obs.ray(2) < 3.2) edgeGuard += (3.2 - obs.ray(2)) * 0.16;
            if (obs.ray(6) < 3.2) edgeGuard -= (3.2 - obs.ray(6)) * 0.16;
        }
        double steer = clamp((desiredCurv * Math.max(fwd, 4.0)) / Math.max(0.35, maxYaw)
                + (desiredCurv * fwd - obs.yawRate()) * 0.11 + slip * 0.35 + edgeGuard, -1.0, 1.0);

        if (obs.forwardSpeed() < 1.0 && obs.ray(4) < 2.2 && !obs.onRoad()) {
            return new Controls(0.0, 1.0, clamp(-Math.signum(obs.headingError()), -1.0, 1.0), 0.0);
        }

        // Strict multi-point lookahead speed check for sharp, accurate late braking
        double vTarget = targetSpeed[idx];
        int checkSteps = Math.max(2, (int) Math.round(Math.max(2.0, fwd * 0.09) / spacing));
        for (int s = 1; s <= checkSteps; s++) {
            vTarget = Math.min(vTarget, targetSpeed[(idx + s) % n]);
        }
        if (!obs.onRoad()) vTarget = Math.min(vTarget, 26.0);
        else if (Math.abs(obs.lateralSpeed()) > 3.8) vTarget *= 0.94;

        double throttle = 0.0, brake = 0.0;
        if (fwd > vTarget + 0.30) {
            brake = clamp((fwd - vTarget) * 0.85, 0.0, 1.0);
        } else if (fwd < vTarget - 0.10) {
            throttle = clamp((vTarget - fwd) * 0.95, 0.0, 1.0);
            if (!obs.onRoad() && Math.abs(steer) > 0.40) throttle = Math.min(throttle, 0.65);
        }

        // Deploy boost hard on every straight and corner exit once braking zone ahead is clear
        int bCheck = (idx + Math.max(1, (int) Math.round((fwd * 0.55 + 10.0) / spacing))) % n;
        boolean clearExit = targetSpeed[bCheck] > fwd + 1.5 && vTarget > fwd + 1.0;
        double boost = (obs.onRoad() && brake == 0.0 && throttle > 0.85 && Math.abs(steer) < 0.28
                && Math.abs(obs.lateralSpeed()) < 2.8 && clearExit && obs.boostEnergy() > 0.02) ? 1.0 : 0.0;

        return new Controls(clamp(throttle, 0.0, 1.0), clamp(brake, 0.0, 1.0), steer, clamp(boost, 0.0, 1.0));
    }

    private static double wrapAngle(double a) {
        while (a > Math.PI) a -= 2.0 * Math.PI;
        while (a < -Math.PI) a += 2.0 * Math.PI;
        return a;
    }

    private static double clamp(double v, double lo, double hi) {
        if (Double.isNaN(v)) return lo;
        return v < lo ? lo : (v > hi ? hi : v);
    }
}
