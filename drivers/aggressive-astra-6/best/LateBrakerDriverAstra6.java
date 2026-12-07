import botracing.api.*;

public class LateBrakerDriverAstra6 implements Driver {
    private int n;
    private double length, spacing, halfWidth, laneLimit;
    private double[] cx, cy, nx, ny, offset;
    private double[] px, py, segment, curvature, limit;
    private double passingBias;

    private static final double GRIP_BUDGET = 22.1;
    private static final double PLAN_BRAKING = 31.5;
    private static final double MAX_SPEED = 55.4;

    public void init(TrackInfo map) {
        length = Math.max(1.0, map.length());
        halfWidth = Math.max(1.0, map.roadWidth() * 0.5);
        laneLimit = Math.max(0.0, Math.min(5.5, halfWidth - 1.65));
        n = Math.max(80, Math.min(5000, (int) Math.ceil(length / 2.5)));
        spacing = length / n;

        cx = new double[n];
        cy = new double[n];
        nx = new double[n];
        ny = new double[n];
        offset = new double[n];
        px = new double[n];
        py = new double[n];
        segment = new double[n];
        curvature = new double[n];
        limit = new double[n];

        int count = map.sampleCount();
        for (int i = 0; i < n; i++) {
            double source = (double) i * count / n;
            int a = (int) source;
            int b = (a + 1) % count;
            double f = source - a;
            cx[i] = lerp(map.x(a), map.x(b), f);
            cy[i] = lerp(map.y(a), map.y(b), f);
            double h = map.heading(a)
                    + f * angle(map.heading(b) - map.heading(a));
            nx[i] = -Math.sin(h);
            ny[i] = Math.cos(h);
        }

        double[] next = new double[n];
        optimizeLine(4, 220, next);
        optimizeLine(2, 300, next);
        optimizeLine(1, 650, next);
        rebuildLine();

        for (int i = 0; i < n; i++) {
            int a = wrap(i - 1);
            int b = wrap(i + 1);
            double ax = px[i] - px[a];
            double ay = py[i] - py[a];
            double bx = px[b] - px[i];
            double by = py[b] - py[i];
            double ab = Math.hypot(ax, ay);
            double bc = Math.hypot(bx, by);
            double ac = Math.hypot(px[b] - px[a], py[b] - py[a]);
            curvature[i] = 2.0 * (ax * by - ay * bx)
                    / Math.max(0.001, ab * bc * ac);
            segment[i] = Math.max(0.05, bc);
        }

        for (int i = 0; i < n; i++) {
            double k = Math.abs(curvature[i]);
            k = Math.max(k, 0.75 * Math.abs(curvature[wrap(i - 1)]));
            k = Math.max(k, 0.75 * Math.abs(curvature[wrap(i + 1)]));
            limit[i] = Math.min(MAX_SPEED,
                    Math.sqrt(GRIP_BUDGET / Math.max(0.0001, k)));
        }

        for (int pass = 0; pass < 4; pass++) {
            for (int i = n - 1; i >= 0; i--) {
                int j = wrap(i + 1);
                limit[i] = Math.min(limit[i], Math.sqrt(
                        limit[j] * limit[j] + 2.0 * PLAN_BRAKING * segment[i]));
            }
        }
        passingBias = 0.0;
    }

    private void optimizeLine(int stride, int iterations, double[] next) {
        for (int iteration = 0; iteration < iterations; iteration++) {
            rebuildLine();
            for (int i = 0; i < n; i++) {
                int a = wrap(i - 2 * stride);
                int b = wrap(i - stride);
                int c = wrap(i + stride);
                int d = wrap(i + 2 * stride);
                double gx = px[a] - 4.0 * px[b] + 6.0 * px[i]
                        - 4.0 * px[c] + px[d];
                double gy = py[a] - 4.0 * py[b] + 6.0 * py[i]
                        - 4.0 * py[c] + py[d];
                double gradient = gx * nx[i] + gy * ny[i]
                        + 0.0008 * offset[i];
                next[i] = clamp(offset[i] - 0.085 * gradient,
                        -laneLimit, laneLimit);
            }
            for (int i = 0; i < n; i++) offset[i] = next[i];
        }
    }

    private void rebuildLine() {
        for (int i = 0; i < n; i++) {
            px[i] = cx[i] + nx[i] * offset[i];
            py[i] = cy[i] + ny[i] * offset[i];
        }
    }

    public Controls decide(Observation o) {
        if (!o.started()) return controls(0.0, 0.0, 0.0, 0.0);

        double u = Math.max(0.0, o.forwardSpeed());
        double speed = Math.max(u, o.speed());
        double ch = Math.cos(o.heading());
        double sh = Math.sin(o.heading());

        int seed = wrap((int) Math.floor(o.trackS() / spacing));
        int search = Math.max(5, (int) Math.ceil(19.0 / spacing));
        int nearest = seed;
        double fraction = 0.0;
        double bestDistance = Double.POSITIVE_INFINITY;

        for (int d = -search; d <= search; d++) {
            int i = wrap(seed + d);
            int j = wrap(i + 1);
            double dx = px[j] - px[i];
            double dy = py[j] - py[i];
            double f = clamp(((o.x() - px[i]) * dx + (o.y() - py[i]) * dy)
                    / Math.max(0.001, dx * dx + dy * dy), 0.0, 1.0);
            double ex = o.x() - px[i] - f * dx;
            double ey = o.y() - py[i] - f * dy;
            double distance = ex * ex + ey * ey;
            if (distance < bestDistance) {
                bestDistance = distance;
                nearest = i;
                fraction = f;
            }
        }

        int nextIndex = wrap(nearest + 1);
        double baseOffset = lerp(offset[nearest], offset[nextIndex], fraction);
        double localK = lerp(curvature[nearest], curvature[nextIndex], fraction);
        double pathError = Math.sqrt(Math.max(0.0, bestDistance));
        double pathHeading = Math.atan2(py[nextIndex] - py[nearest],
                px[nextIndex] - px[nearest]);
        double pathHeadingError = Math.abs(angle(o.heading() - pathHeading));
        double lateral = Math.abs(o.lateralSpeed());

        double requestedBias = 0.0;
        boolean trafficAhead = false;
        double trafficCap = MAX_SPEED;
        double bend = localK;
        for (int j = 0; j < 8; j++) {
            double k = o.aheadCurvature(j);
            if (Math.abs(k) > Math.abs(bend)) bend = k;
        }

        for (int i = 0; i < o.otherCount(); i++) {
            double x = o.otherX(i);
            double y = o.otherY(i);

            if (x > 0.0 && x < 34.0 && Math.abs(y) < 5.0) {
                trafficAhead = true;
                if (requestedBias == 0.0
                        && (o.otherSpeed(i) < speed + 1.0 || x < 17.0)) {
                    double side = Math.abs(bend) > 0.0025
                            ? Math.signum(bend) : (y >= 0.0 ? -1.0 : 1.0);
                    double otherOffset = o.trackOffset()
                            + x * Math.sin(o.headingError())
                            + y * Math.cos(o.headingError());
                    double desired = clamp(otherOffset + side * 3.15,
                            -laneLimit, laneLimit);
                    if (Math.abs(desired - otherOffset) < 2.75) {
                        desired = clamp(otherOffset - side * 3.15,
                                -laneLimit, laneLimit);
                    }
                    if (Math.abs(desired - otherOffset) >= 2.65) {
                        requestedBias = clamp(desired - baseOffset, -3.4, 3.4);
                    }
                }

                double closing = Math.max(0.0, -o.otherVx(i));
                double predictedY = y + 0.35 * o.otherVy(i);
                if (x < 5.0 + closing * 0.5 && Math.abs(predictedY) < 2.55) {
                    trafficCap = Math.min(trafficCap,
                            Math.max(7.0, o.otherSpeed(i) - 1.0 + (x - 4.0) * 1.5));
                }
            }

            if (x <= 0.0 && x > -6.0 && Math.abs(y) < 3.2
                    && Math.abs(passingBias) > 0.8 && requestedBias == 0.0) {
                requestedBias = passingBias;
            }
        }

        passingBias += clamp(requestedBias - passingBias, -0.055, 0.055);

        // Keep the proven high-speed preview, but follow tight apexes more
        // closely instead of cutting across them and correcting on the exit.
        double tightness = clamp((Math.abs(localK) - 0.025) / 0.040, 0.0, 1.0);
        double look = 4.4 + 0.31 * u - 1.1 * tightness;
        double remaining = look + fraction * segment[nearest];
        int target = nearest;
        for (int steps = 0; steps < n && remaining > segment[target]; steps++) {
            remaining -= segment[target];
            target = wrap(target + 1);
        }
        int targetNext = wrap(target + 1);
        double tf = clamp(remaining / segment[target], 0.0, 1.0);

        double tx = lerp(px[target], px[targetNext], tf);
        double ty = lerp(py[target], py[targetNext], tf);
        double targetOffset = lerp(offset[target], offset[targetNext], tf);
        double normalX = lerp(nx[target], nx[targetNext], tf);
        double normalY = lerp(ny[target], ny[targetNext], tf);
        double normalLength = Math.max(0.001, Math.hypot(normalX, normalY));
        normalX /= normalLength;
        normalY /= normalLength;

        double wantedOffset = clamp(targetOffset + passingBias,
                -laneLimit, laneLimit);
        if (!o.onRoad()) wantedOffset *= 0.35;
        tx += normalX * (wantedOffset - targetOffset);
        ty += normalY * (wantedOffset - targetOffset);

        double dx = tx - o.x();
        double dy = ty - o.y();
        double forward = dx * ch + dy * sh;
        double right = -dx * sh + dy * ch;
        double slip = clamp(Math.atan2(o.lateralSpeed(), Math.max(6.0, u)),
                -0.3, 0.3) * 0.45;
        double correctedRight = right * Math.cos(slip) - forward * Math.sin(slip);
        double pursuitK = 2.0 * correctedRight
                / Math.max(9.0, forward * forward + right * right);

        double grip = 23.0 * (o.onRoad() ? 1.0 : 0.45);
        double yawCapacity = Math.min(Math.min(Math.max(u, 0.5) / 5.5, 2.6),
                1.12 * grip / Math.max(u, 1.0));
        double desiredYaw = u * pursuitK;
        double steer = (desiredYaw + 0.14 * (desiredYaw - o.yawRate()))
                / Math.max(0.08, yawCapacity);

        if (forward < 0.5 || u < 4.0) {
            steer = 1.65 * Math.atan2(right, forward);
        }

        double advance = fraction * segment[nearest] + 0.085 * u + 0.45;
        int vi = nearest;
        for (int steps = 0; steps < n && advance > segment[vi]; steps++) {
            advance -= segment[vi];
            vi = wrap(vi + 1);
        }
        int vj = wrap(vi + 1);
        double vf = clamp(advance / segment[vi], 0.0, 1.0);
        double profileSpeed = lerp(limit[vi], limit[vj], vf);
        double safe = profileSpeed;
        double profileAcceleration =
                (limit[vj] * limit[vj] - limit[vi] * limit[vi])
                        / (2.0 * segment[vi]);
        double plannedAcceleration = clamp(profileAcceleration, -PLAN_BRAKING, 0.0);

        if (Math.abs(passingBias) > 0.8 && Math.abs(localK) > 0.008) {
            safe = Math.min(safe,
                    Math.sqrt(18.7 / Math.max(0.0001, Math.abs(localK))));
        }
        safe = Math.min(safe, trafficCap);

        double headingError = Math.abs(angle(o.headingError()));
        if (!o.onRoad()) {
            safe = Math.min(safe, 15.0);
        } else if (pathError > 3.5 && Math.abs(passingBias) < 0.5) {
            safe = Math.min(safe, Math.max(15.0, 33.0 - 3.0 * (pathError - 3.5)));
        }

        double recoveryAngle = o.onRoad() ? pathHeadingError : headingError;
        if (recoveryAngle > 0.65) {
            safe = Math.min(safe,
                    Math.max(8.0, 25.0 - 15.0 * (recoveryAngle - 0.65)));
        }
        if ((!o.onRoad() || headingError > 0.45) && o.ray(4) < 15.0) {
            safe = Math.min(safe,
                    Math.sqrt(36.0 * Math.max(1.0, o.ray(4) - 2.0)));
        }

        if (o.onRoad() && lateral > 3.0) {
            safe = Math.min(safe, Math.max(12.0, u - 1.5 * (lateral - 3.0)));
        }

        // Feed forward the opening speed envelope as well as its braking
        // envelope. Otherwise every hairpin exit waits for a speed deficit.
        // Disable this assistance whenever a recovery or traffic cap intervenes.
        if (profileAcceleration > 0.0
                && safe >= profileSpeed - 0.01 && safe > u
                && o.onRoad() && pathError < 1.8
                && pathHeadingError < 0.25 && lateral < 2.0
                && Math.abs(passingBias) < 0.8) {
            double exitAuthority = clamp((safe - u) / 1.2, 0.0, 1.0);
            plannedAcceleration = Math.min(7.0, 0.75 * profileAcceleration)
                    * exitAuthority;
        }

        double acceleration = plannedAcceleration + 5.2 * (safe - u);
        double resistance = 0.0071 * u * u + 0.4;
        if (!o.onRoad()) resistance += 0.55 * u;
        double effort = acceleration + resistance;
        double throttle = effort > 0.0 ? effort / 15.0 : 0.0;
        double brake = effort < 0.0 ? -effort / 30.0 : 0.0;

        if (u < 1.0) {
            throttle = Math.max(throttle, 0.35);
            brake = 0.0;
        }

        double boostK = Math.abs(localK);
        double boostHorizon = 12.0 + 0.35 * u;
        double traveled = (1.0 - fraction) * segment[nearest];
        double boostSafe = safe;
        int bi = nextIndex;
        for (int steps = 0; steps < n && traveled <= boostHorizon; steps++) {
            boostK = Math.max(boostK, Math.abs(curvature[bi]));
            boostSafe = Math.min(boostSafe, limit[bi]);
            traveled += segment[bi];
            bi = wrap(bi + 1);
        }

        double boost = 0.0;
        double boostedSpeed = u + 2.0;
        boolean straight = boostK < 0.0048;
        // Permit boost on slower opening bends, not just large-radius exits.
        boolean gentleExit = boostK < 0.030
                && boostK * boostedSpeed * boostedSpeed < 19.2;
        if (o.onRoad() && o.boostEnergy() > 0.01
                && brake == 0.0 && throttle > 0.9
                && safe > u + 1.7 && boostSafe > u + 1.0
                && plannedAcceleration > -1.0
                && (straight || gentleExit)
                && pathHeadingError < 0.18 && lateral < 1.8
                && pathError < 1.9 && Math.abs(steer) < 0.82
                && (!trafficAhead || Math.abs(passingBias) > 2.2)) {
            boost = 1.0;
        }

        return controls(throttle, brake, steer, boost);
    }

    private int wrap(int i) {
        int r = i % n;
        return r < 0 ? r + n : r;
    }

    private static double lerp(double a, double b, double f) {
        return a + (b - a) * f;
    }

    private static double angle(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    private static double clamp(double x, double low, double high) {
        if (!Double.isFinite(x)) return low;
        return Math.max(low, Math.min(high, x));
    }

    private static Controls controls(double throttle, double brake,
                                     double steering, double boost) {
        return new Controls(clamp(throttle, 0.0, 1.0),
                clamp(brake, 0.0, 1.0),
                clamp(steering, -1.0, 1.0),
                clamp(boost, 0.0, 1.0));
    }
}
