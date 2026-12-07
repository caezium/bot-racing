import botracing.api.*;

public class SmoothLineDriverSol61 implements Driver {
    private int n;
    private double halfWidth, spacing;
    private double[] cx, cy, nx, ny;
    private double[] px, py, heading, curvature, segmentLength, speed;
    private double[] offsets, nextOffsets;

    public void init(TrackInfo map) {
        double length = map.length();
        halfWidth = map.roadWidth() * 0.5;
        n = Math.max(64, (int) Math.ceil(length / 2.2));
        spacing = length / n;

        cx = new double[n];
        cy = new double[n];
        nx = new double[n];
        ny = new double[n];
        px = new double[n];
        py = new double[n];
        heading = new double[n];
        curvature = new double[n];
        segmentLength = new double[n];
        speed = new double[n];
        offsets = new double[n];
        nextOffsets = new double[n];

        int samples = map.sampleCount();
        for (int i = 0; i < n; i++) {
            double f = (double) i * samples / n;
            int a = (int) f;
            double t = f - a;
            int b = (a + 1) % samples;
            a %= samples;

            cx[i] = mix(map.x(a), map.x(b), t);
            cy[i] = mix(map.y(a), map.y(b), t);
            double h = map.heading(a)
                    + angle(map.heading(b) - map.heading(a)) * t;
            nx[i] = -Math.sin(h);
            ny[i] = Math.cos(h);
        }

        // Spread curvature changes farther through linked bends, while
        // preserving the accepted road-edge tracking reserve.
        double allowance = Math.max(0, halfWidth - 1.9);
        for (int iteration = 0; iteration < 6000; iteration++) {
            updatePositions();
            for (int i = 0; i < n; i++) {
                int a = wrap(i - 2);
                int b = wrap(i - 1);
                int c = wrap(i + 1);
                int d = wrap(i + 2);

                double gx = px[a] - 4 * px[b] + 6 * px[i]
                        - 4 * px[c] + px[d];
                double gy = py[a] - 4 * py[b] + 6 * py[i]
                        - 4 * py[c] + py[d];

                nextOffsets[i] = clamp(
                        offsets[i] - 0.065 * (gx * nx[i] + gy * ny[i]),
                        -allowance, allowance);
            }
            double[] swap = offsets;
            offsets = nextOffsets;
            nextOffsets = swap;
        }
        updatePositions();

        for (int i = 0; i < n; i++) {
            int a = wrap(i - 1);
            int b = wrap(i + 1);
            heading[i] = Math.atan2(py[b] - py[a], px[b] - px[a]);
            segmentLength[i] = Math.max(0.1,
                    Math.hypot(px[b] - px[i], py[b] - py[i]));

            double ux = px[i] - px[a];
            double uy = py[i] - py[a];
            double vx = px[b] - px[i];
            double vy = py[b] - py[i];
            double denominator = Math.hypot(ux, uy)
                    * Math.hypot(vx, vy)
                    * Math.hypot(px[b] - px[a], py[b] - py[a]);

            curvature[i] = denominator > 1e-6
                    ? 2 * (ux * vy - uy * vx) / denominator : 0;
        }

        for (int i = 0; i < n; i++) {
            // Keep a local curvature envelope, without unnecessarily
            // extending every hairpin's minimum speed along its exit.
            double k = 0;
            for (int j = -1; j <= 1; j++) {
                k = Math.max(k, Math.abs(curvature[wrap(i + j)]));
            }
            speed[i] = Math.min(54.0,
                    Math.sqrt(22.4 / Math.max(k, 1e-5)));
        }

        // Retain a braking reserve and a feasible, smooth acceleration ramp.
        for (int pass = 0; pass < 4; pass++) {
            for (int i = n - 1; i >= 0; i--) {
                int j = wrap(i + 1);
                speed[i] = Math.min(speed[i],
                        Math.sqrt(speed[j] * speed[j]
                                + 48.0 * segmentLength[i]));
            }
            for (int i = 0; i < n; i++) {
                int j = wrap(i + 1);
                speed[j] = Math.min(speed[j],
                        Math.sqrt(speed[i] * speed[i]
                                + 22.0 * segmentLength[i]));
            }
        }
    }

    public Controls decide(Observation obs) {
        if (!obs.started()) {
            return controls(0, 0, 0, 0);
        }

        double u = Math.max(0, obs.forwardSpeed());
        int approximate = wrap((int) Math.floor(obs.trackS() / spacing));
        int nearest = approximate;
        double fraction = 0;
        double bestDistance = Double.POSITIVE_INFINITY;

        for (int j = -18; j <= 18; j++) {
            int i = wrap(approximate + j);
            int next = wrap(i + 1);
            double dx = px[next] - px[i];
            double dy = py[next] - py[i];
            double denominator = dx * dx + dy * dy;
            double t = denominator > 1e-9
                    ? clamp(((obs.x() - px[i]) * dx
                    + (obs.y() - py[i]) * dy) / denominator, 0, 1) : 0;
            double ex = px[i] + t * dx - obs.x();
            double ey = py[i] + t * dy - obs.y();
            double distance = ex * ex + ey * ey;

            if (distance < bestDistance) {
                bestDistance = distance;
                nearest = i;
                fraction = t;
            }
        }

        int next = wrap(nearest + 1);
        double targetX = mix(px[nearest], px[next], fraction);
        double targetY = mix(py[nearest], py[next], fraction);
        double pathHeading = heading[nearest]
                + angle(heading[next] - heading[nearest]) * fraction;

        double rightX = -Math.sin(pathHeading);
        double rightY = Math.cos(pathHeading);
        double crossError = (targetX - obs.x()) * rightX
                + (targetY - obs.y()) * rightY;
        double trackingError = Math.abs(crossError);
        double slipAngle = Math.atan2(obs.lateralSpeed(), Math.max(6, u));
        double headingError = angle(
                pathHeading - obs.heading() - 0.65 * slipAngle);

        // Preview only the feed-forward geometry: feedback remains tied
        // to the closest point, avoiding pure-pursuit corner cutting.
        double preview = fraction * segmentLength[nearest] + 0.11 * u;
        int previewIndex = nearest;
        for (int j = 0; j < n && preview > segmentLength[previewIndex]; j++) {
            preview -= segmentLength[previewIndex];
            previewIndex = wrap(previewIndex + 1);
        }

        int previewNext = wrap(previewIndex + 1);
        double previewFraction = clamp(
                preview / segmentLength[previewIndex], 0, 1);
        double feedCurvature = mix(curvature[previewIndex],
                curvature[previewNext], previewFraction);

        double desiredYaw = u * feedCurvature
                + 2.8 * headingError
                + 3.2 * crossError / Math.max(8, u);
        double grip = obs.onRoad() ? 23.0 : 23.0 * 0.45;
        double yawLimit = Math.min(Math.max(0.3, u) / 5.5,
                Math.min(2.6, 1.12 * grip / Math.max(u, 1)));
        double steer = (desiredYaw + 0.06 * (desiredYaw - obs.yawRate()))
                / Math.max(0.05, yawLimit);

        double safe = mix(speed[previewIndex], speed[previewNext],
                previewFraction);
        double plannedAcceleration =
                (speed[previewNext] * speed[previewNext]
                - speed[previewIndex] * speed[previewIndex])
                / (2 * segmentLength[previewIndex]);
        plannedAcceleration = clamp(plannedAcceleration, -24.0, 11);

        double originalSafe = safe;
        if (trackingError > 1.1) {
            safe = Math.min(safe,
                    Math.max(12, originalSafe - 3.0 * (trackingError - 1.1)));
        }
        if (Math.abs(headingError) > 0.35) {
            safe = Math.min(safe,
                    Math.max(9, 24 - 18 * Math.abs(headingError)));
        }
        if (!obs.onRoad()) {
            safe = Math.min(safe, 13);
        }
        if (Math.abs(obs.trackOffset()) > halfWidth - 0.35) {
            safe = Math.min(safe, 20);
        }

        // Yield speed rather than making sudden lateral traffic corrections.
        for (int i = 0; i < obs.otherCount(); i++) {
            double x = obs.otherX(i);
            double y = obs.otherY(i);
            if (x > 0 && x < 21 && Math.abs(y) < 2.7) {
                double otherForward = Math.max(0, u + obs.otherVx(i));
                double followingSpeed =
                        otherForward + Math.max(0, x - 5.0) * 0.8;
                safe = Math.min(safe, Math.max(4, followingSpeed));
            }
        }

        if (safe < originalSafe - 0.5) {
            plannedAcceleration = Math.min(plannedAcceleration, 0);
        }

        double drag = 0.0071 * u * u + 0.4;
        double demand = plannedAcceleration + 3.2 * (safe - u) + drag;
        double boost = 0;

        // Allow earlier launch assistance and boost on gentle corner exits,
        // but never while the line controller is working near the grip limit.
        double lateralDemand = u * u * Math.abs(feedCurvature);
        boolean settled = Math.abs(steer) < 0.58
                && lateralDemand < 13.5
                && Math.abs(headingError) < 0.09
                && trackingError < 0.8
                && obs.onRoad();

        if (settled && obs.boostEnergy() > 0.02
                && safe > u + 1.6 && demand > 15.5 && u > 5) {
            double clearanceSpeed = 60;
            double distance = 0;
            double clearanceDistance = 23 + 0.20 * u;
            int i = nearest;

            for (int j = 0; j < n && distance < clearanceDistance; j++) {
                clearanceSpeed = Math.min(clearanceSpeed, speed[i]);
                distance += segmentLength[i];
                i = wrap(i + 1);
            }
            if (clearanceSpeed > u + 1.5) {
                boost = clamp((demand - 15) / 9, 0, 1);
            }
        }

        double throttle;
        double brake;
        if (demand >= 0) {
            throttle = clamp((demand - 9 * boost) / 15, 0, 1);
            brake = 0;
        } else {
            throttle = 0;
            brake = clamp(-demand / 30, 0, 1);
            boost = 0;
        }

        if (u < 2.0 && safe > 3.0) {
            throttle = Math.max(throttle, 0.4);
            brake = 0;
            boost = 0;
        }

        return controls(throttle, brake, steer, boost);
    }

    private void updatePositions() {
        for (int i = 0; i < n; i++) {
            px[i] = cx[i] + nx[i] * offsets[i];
            py[i] = cy[i] + ny[i] * offsets[i];
        }
    }

    private int wrap(int i) {
        int r = i % n;
        return r < 0 ? r + n : r;
    }

    private static double mix(double a, double b, double t) {
        return a + (b - a) * t;
    }

    private static double angle(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    private static double clamp(double v, double lo, double hi) {
        if (!Double.isFinite(v)) return lo;
        return Math.max(lo, Math.min(hi, v));
    }

    private static Controls controls(double throttle, double brake,
                                     double steering, double boost) {
        return new Controls(clamp(throttle, 0, 1), clamp(brake, 0, 1),
                clamp(steering, -1, 1), clamp(boost, 0, 1));
    }
}
