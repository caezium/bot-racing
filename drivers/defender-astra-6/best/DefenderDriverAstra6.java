import botracing.api.*;

public class DefenderDriverAstra6 implements Driver {
    private int n;
    private double length, spacing, halfWidth, lineLimit;
    private double[] cx, cy, heading, offset, px, py, curvature, speedLimit;
    private double defensiveShift;

    private static final double DT = 1.0 / 60.0;
    private static final double BRAKING = 24.5;

    public void init(TrackInfo map) {
        n = map.sampleCount();
        length = map.length();
        spacing = length / n;
        halfWidth = map.roadWidth() * 0.5;
        lineLimit = Math.max(0, halfWidth - 2.8);

        cx = map.xs();
        cy = map.ys();
        heading = map.headings();
        offset = new double[n];
        px = new double[n];
        py = new double[n];
        curvature = new double[n];
        speedLimit = new double[n];

        double[] next = new double[n];

        // Keep the validated racing-line geometry and its generous edge margin.
        for (int iteration = 0; iteration < 260; iteration++) {
            rebuildLine();
            int h = Math.max(1, (int) Math.round(
                    (iteration % 3 == 0 ? 7.0 : 4.0) / spacing));
            h = Math.min(h, Math.max(1, n / 8));

            for (int i = 0; i < n; i++) {
                int a = wrap(i - 2 * h);
                int b = wrap(i - h);
                int c = wrap(i + h);
                int d = wrap(i + 2 * h);

                double dx = -px[a] + 4 * px[b] - 6 * px[i]
                        + 4 * px[c] - px[d];
                double dy = -py[a] + 4 * py[b] - 6 * py[i]
                        + 4 * py[c] - py[d];
                double change = -Math.sin(heading[i]) * dx
                        + Math.cos(heading[i]) * dy;

                next[i] = clamp(offset[i] + 0.055 * change
                        - 0.0003 * offset[i], -lineLimit, lineLimit);
            }

            double[] swap = offset;
            offset = next;
            next = swap;
        }
        rebuildLine();

        int h = Math.max(1, (int) Math.round(2.5 / spacing));
        h = Math.min(h, Math.max(1, n / 8));

        for (int i = 0; i < n; i++) {
            int a = wrap(i - h);
            int b = wrap(i + h);
            double ax = px[i] - px[a];
            double ay = py[i] - py[a];
            double bx = px[b] - px[i];
            double by = py[b] - py[i];
            double distance = 0.5 * (Math.hypot(ax, ay) + Math.hypot(bx, by));

            curvature[i] = angle(Math.atan2(by, bx) - Math.atan2(ay, ax))
                    / Math.max(0.1, distance);
        }

        for (int i = 0; i < n; i++) {
            double k = Math.abs(curvature[i]);
            for (int j = 1; j <= h; j++) {
                k = Math.max(k, Math.abs(curvature[wrap(i - j)]));
                k = Math.max(k, Math.abs(curvature[wrap(i + j)]));
            }

            // Recover corner-sector time without exceeding asphalt grip.
            // Tight hairpins retain additional reserve for tracking corrections.
            double lateralBudget = 22.0
                    - 0.4 * clamp((k - 0.045) / 0.045, 0, 1);
            speedLimit[i] = Math.min(54.5,
                    Math.sqrt(lateralBudget / Math.max(k, 0.0001)));
        }

        for (int pass = 0; pass < 3; pass++) {
            for (int i = n - 1; i >= 0; i--) {
                int j = wrap(i + 1);
                double ds = Math.max(0.05,
                        Math.hypot(px[j] - px[i], py[j] - py[i]));
                speedLimit[i] = Math.min(speedLimit[i],
                        Math.sqrt(speedLimit[j] * speedLimit[j]
                                + 2 * BRAKING * ds));
            }
        }
        defensiveShift = 0;
    }

    private void rebuildLine() {
        for (int i = 0; i < n; i++) {
            px[i] = cx[i] - Math.sin(heading[i]) * offset[i];
            py[i] = cy[i] + Math.cos(heading[i]) * offset[i];
        }
    }

    public Controls decide(Observation obs) {
        if (!obs.started()) {
            defensiveShift = 0;
            return controls(0, 0, 0, 0);
        }

        double s = obs.trackS();
        double u = Math.max(0, obs.forwardSpeed());
        double velocity = Math.max(u, obs.speed());

        boolean pursued = false;
        for (int i = 0; i < obs.otherCount(); i++) {
            if (obs.otherGap(i) < 0 && obs.otherGap(i) > -15
                    && Math.abs(obs.otherX(i)) < 19
                    && Math.abs(obs.otherY(i)) < halfWidth + 2) {
                pursued = true;
            }
        }

        double bend = 0;
        for (int i = 1; i <= 9; i++) {
            double k = obs.aheadCurvature(i);
            if (Math.abs(k) > 0.004) {
                bend = k;
                break;
            }
        }

        double wantedShift = 0;
        if (pursued && bend != 0 && obs.onRoad()
                && Math.abs(obs.headingError()) < 0.35
                && Math.abs(obs.lateralSpeed()) < 2.5
                && Math.abs(obs.trackOffset()) < halfWidth - 1.8) {
            double inside = Math.copySign(Math.max(0, halfWidth - 2.4), bend);
            wantedShift = clamp(inside - sample(offset, s + 15), -1.7, 1.7);
        }

        // Do not sweep into a car that has already established overlap.
        for (int i = 0; i < obs.otherCount(); i++) {
            double futureY = obs.otherY(i) + 0.25 * obs.otherVy(i);
            if (Math.abs(obs.otherX(i)) < 6
                    && Math.min(Math.abs(obs.otherY(i)), Math.abs(futureY)) < 4.2
                    && (wantedShift - defensiveShift) * obs.otherY(i) > 0) {
                wantedShift = defensiveShift;
            }
        }

        defensiveShift += clamp(wantedShift - defensiveShift,
                -1.05 * DT, 1.05 * DT);

        // Slightly shorten pursuit in hairpins, avoiding excessive apex cutting.
        double tightness = Math.max(
                Math.abs(sample(curvature, s + 6)),
                Math.abs(sample(curvature, s + 14)));
        double look = 6.0 + 0.30 * u
                - 0.8 * clamp((tightness - 0.045) / 0.045, 0, 1);
        double prediction = 0.085;
        double targetS = s + look + u * prediction;
        double q = coordinate(targetS);
        int i0 = (int) q;
        int i1 = wrap(i0 + 1);
        double f = q - i0;

        double tx = px[i0] + f * (px[i1] - px[i0]);
        double ty = py[i0] + f * (py[i1] - py[i0]);
        double th = heading[i0] + f * angle(heading[i1] - heading[i0]);
        double baseOffset = offset[i0] + f * (offset[i1] - offset[i0]);
        double targetLimit = Math.max(0, halfWidth - 2.3);
        double shift = clamp(baseOffset + defensiveShift,
                -targetLimit, targetLimit) - baseOffset;

        if (Math.abs(obs.trackOffset()) > halfWidth - 1.2) {
            shift = clamp(baseOffset + shift,
                    -lineLimit * 0.45, lineLimit * 0.45) - baseOffset;
        }

        tx -= Math.sin(th) * shift;
        ty += Math.cos(th) * shift;

        double predictedX = obs.x() + obs.vx() * prediction;
        double predictedY = obs.y() + obs.vy() * prediction;
        double predictedHeading = obs.heading() + obs.yawRate() * prediction;
        double dx = tx - predictedX;
        double dy = ty - predictedY;
        double ch = Math.cos(predictedHeading);
        double sh = Math.sin(predictedHeading);
        double forward = dx * ch + dy * sh;
        double right = -dx * sh + dy * ch;
        double distanceSquared = Math.max(9, dx * dx + dy * dy);

        double desiredYaw = 2 * Math.max(3.5, u) * right / distanceSquared;
        double slip = Math.atan2(obs.lateralSpeed(), Math.max(5, u));
        desiredYaw -= 0.65 * Math.max(4, u) * slip / Math.max(8, look);

        double grip = obs.onRoad() ? 23 : 23 * 0.45;
        double yawCapacity = Math.min(Math.max(u, 0.5) / 5.5,
                Math.min(2.6, 1.12 * grip / Math.max(u, 1)));
        double steering = desiredYaw / Math.max(0.09, yawCapacity);

        double aimAngle = Math.atan2(right, forward);
        if (u < 9 && Math.abs(aimAngle) > 0.8) {
            steering = 1.6 * aimAngle;
        }

        double plannedSpeed = sample(speedLimit, s + u * 0.12);
        double safeSpeed = plannedSpeed;

        if (Math.abs(defensiveShift) > 0.25) {
            double insideLoad = 0;
            for (int j = 0; j < 4; j++) {
                insideLoad = Math.max(insideLoad,
                        sample(curvature, s + j * 8) * defensiveShift);
            }
            double radiusFactor = Math.sqrt(clamp(1 - insideLoad, 0.70, 1));
            safeSpeed *= Math.min(0.97, 0.98 * radiusFactor);
        }

        double lateralError = obs.trackOffset()
                - sample(offset, s) - defensiveShift;

        if (Math.abs(lateralError) > 2.5) {
            safeSpeed = Math.min(safeSpeed,
                    Math.max(14, plannedSpeed
                            - 2.5 * (Math.abs(lateralError) - 2.5)));
        }
        if (Math.abs(obs.headingError()) > 0.5) {
            safeSpeed = Math.min(safeSpeed,
                    Math.max(10, 27 - 18 * (Math.abs(obs.headingError()) - 0.5)));
        }
        if (!obs.onRoad()) {
            safeSpeed = Math.min(safeSpeed, 13);
        } else if (Math.abs(obs.trackOffset()) > halfWidth - 0.6) {
            safeSpeed = Math.min(safeSpeed, 21);
        }
        if (Math.abs(obs.lateralSpeed()) > 4) {
            safeSpeed = Math.min(safeSpeed, Math.max(15, velocity - 3));
        }

        boolean trafficAhead = false;
        for (int i = 0; i < obs.otherCount(); i++) {
            double x = obs.otherX(i);
            double y = obs.otherY(i);
            double futureY = y + 0.35 * obs.otherVy(i);
            if (x > 0 && x < 10 + 0.35 * u
                    && (Math.abs(y) < 2.9 || Math.abs(futureY) < 2.9)) {
                trafficAhead = true;
                double leadSpeed = Math.max(0, u + obs.otherVx(i));
                double gap = Math.max(0, x - 4.3);
                double followingSpeed = Math.sqrt(leadSpeed * leadSpeed
                        + 2 * 11 * gap);
                if (x < 5) followingSpeed = Math.max(0, leadSpeed - 2);
                safeSpeed = Math.min(safeSpeed, followingSpeed);
            }
        }

        double v0 = sample(speedLimit, s);
        double v1 = sample(speedLimit, s + 4);
        double profileAcceleration = clamp(
                (v1 * v1 - v0 * v0) / 8, -BRAKING, 10);

        if (safeSpeed < plannedSpeed - 0.5) {
            profileAcceleration = Math.min(profileAcceleration, 0);
        }

        double drag = 0.0071 * u * u + 0.4;
        if (!obs.onRoad()) drag += 0.55 * u;
        double requiredForce = profileAcceleration
                + 4 * (safeSpeed - velocity) + drag;

        double throttle = requiredForce > 0 ? requiredForce / 15 : 0;
        double brake = requiredForce < 0 ? -requiredForce / 30 : 0;
        double boost = 0;

        // Earlier launch assistance and less restrictive, still grip-safe exits.
        double nearHorizon = Math.max(14, 0.65 * u);
        double farHorizon = Math.max(25, 1.10 * u);
        if (obs.onRoad() && obs.boostEnergy() > 0.06
                && !trafficAhead
                && u > 6 && u < safeSpeed - 1.6
                && Math.abs(lateralError) < 1.3
                && Math.abs(obs.headingError()) < 0.19
                && Math.abs(obs.lateralSpeed()) < 2
                && Math.abs(steering) < 0.68
                && Math.abs(obs.trackOffset()) < halfWidth - 1.8
                && brake == 0
                && sample(speedLimit, s + nearHorizon) > u + 1.5
                && sample(speedLimit, s + farHorizon) > u) {
            boost = clamp((requiredForce - 15) / 9, 0, 1);
        }

        // Never accidentally engage reverse while waiting behind traffic.
        if (u < 1 && safeSpeed < 1) {
            brake = 0;
            throttle = 0;
            boost = 0;
        }

        return controls(throttle, brake, steering, boost);
    }

    private double coordinate(double s) {
        double wrapped = s % length;
        if (wrapped < 0) wrapped += length;
        return Math.min(n - 1.0e-9, wrapped / spacing);
    }

    private double sample(double[] values, double s) {
        double q = coordinate(s);
        int i = (int) q;
        return values[i] + (q - i) * (values[wrap(i + 1)] - values[i]);
    }

    private int wrap(int i) {
        int result = i % n;
        return result < 0 ? result + n : result;
    }

    private static double angle(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    private static double clamp(double v, double low, double high) {
        if (!Double.isFinite(v)) return Math.max(low, Math.min(high, 0));
        return Math.max(low, Math.min(high, v));
    }

    private static Controls controls(double throttle, double brake,
                                     double steering, double boost) {
        return new Controls(clamp(throttle, 0, 1), clamp(brake, 0, 1),
                clamp(steering, -1, 1), clamp(boost, 0, 1));
    }
}
