import botracing.api.*;

public class SmoothLineDriverAstra6 implements Driver {
    private int count;
    private double length, spacing, halfWidth, lineLimit;
    private double[] cx, cy, nx, ny, px, py;
    private double[] offset, curvature, speedLimit, lineScale;
    private double previousSteer;

    @Override
    public void init(TrackInfo map) {
        length = Math.max(1.0, map.length());
        halfWidth = Math.max(1.0, map.roadWidth() * 0.5);
        lineLimit = Math.max(0.0, halfWidth - 2.35);
        count = Math.max(64, Math.min(4096,
                (int) Math.ceil(length / 2.7)));
        spacing = length / count;

        cx = new double[count];
        cy = new double[count];
        nx = new double[count];
        ny = new double[count];
        px = new double[count];
        py = new double[count];
        offset = new double[count];
        curvature = new double[count];
        speedLimit = new double[count];
        lineScale = new double[count];

        int samples = map.sampleCount();
        for (int i = 0; i < count; i++) {
            double f = (double) i * samples / count;
            int a = Math.min(samples - 1, (int) f);
            int b = (a + 1) % samples;
            double t = f - a;

            cx[i] = lerp(map.x(a), map.x(b), t);
            cy[i] = lerp(map.y(a), map.y(b), t);
            double h = map.heading(a)
                    + angle(map.heading(b) - map.heading(a)) * t;
            nx[i] = -Math.sin(h);
            ny[i] = Math.cos(h);
            px[i] = cx[i];
            py[i] = cy[i];
        }

        // Retain the clean, inset minimum-bending racing line.
        for (int stage = 0; stage < 3; stage++) {
            int stride = stage == 0 ? 4 : stage == 1 ? 2 : 1;
            int iterations = stage == 0 ? 450 : stage == 1 ? 650 : 1000;
            double tension = 0.014;

            for (int iteration = 0; iteration < iterations; iteration++) {
                boolean reverse = (iteration & 1) != 0;
                for (int j = 0; j < count; j++) {
                    int i = reverse ? count - 1 - j : j;
                    int m1 = wrapIndex(i - stride);
                    int p1 = wrapIndex(i + stride);
                    int m2 = wrapIndex(i - 2 * stride);
                    int p2 = wrapIndex(i + 2 * stride);

                    double fx = -px[m2] + 4.0 * px[m1] - 6.0 * px[i]
                            + 4.0 * px[p1] - px[p2]
                            + tension * (px[m1] - 2.0 * px[i] + px[p1]);
                    double fy = -py[m2] + 4.0 * py[m1] - 6.0 * py[i]
                            + 4.0 * py[p1] - py[p2]
                            + tension * (py[m1] - 2.0 * py[i] + py[p1]);

                    double gradient = fx * nx[i] + fy * ny[i]
                            - 0.0005 * offset[i];
                    double next = clamp(offset[i]
                                    + 0.82 * gradient / (6.0 + 2.0 * tension),
                            -lineLimit, lineLimit);
                    offset[i] = next;
                    px[i] = cx[i] + nx[i] * next;
                    py[i] = cy[i] + ny[i] * next;
                }
            }
        }

        for (int i = 0; i < count; i++) {
            double near = geometricCurvature(i, 1);
            double wide = geometricCurvature(i, 2);
            curvature[i] = Math.abs(near) >= Math.abs(wide) ? near : wide;

            int previous = wrapIndex(i - 1);
            int next = (i + 1) % count;
            lineScale[i] = clamp(
                    (Math.hypot(px[i] - px[previous], py[i] - py[previous])
                    + Math.hypot(px[next] - px[i], py[next] - py[i]))
                            / (2.0 * spacing), 0.35, 2.5);
        }

        for (int i = 0; i < count; i++) {
            double k = Math.abs(curvature[i]);
            k = Math.max(k, Math.abs(curvature[wrapIndex(i - 1)]));
            k = Math.max(k, Math.abs(curvature[wrapIndex(i + 1)]));

            // Carry slightly more speed in settled bends, not abrupt reversals.
            double change = Math.abs(curvature[wrapIndex(i + 2)]
                    - curvature[wrapIndex(i - 2)]);
            double transition = clamp((change - 0.012) * 25.0, 0.0, 0.7);
            double lateralBudget = 21.1 - 1.6 * transition;
            speedLimit[i] = Math.min(55.0,
                    Math.sqrt(lateralBudget / Math.max(k, 0.0001)));
        }

        for (int pass = 0; pass < 4; pass++) {
            for (int i = count - 1; i >= 0; i--) {
                int next = (i + 1) % count;
                double ds = Math.hypot(px[next] - px[i], py[next] - py[i]);
                speedLimit[i] = Math.min(speedLimit[i],
                        Math.sqrt(speedLimit[next] * speedLimit[next]
                                + 2.0 * 23.0 * ds));
            }
        }
        previousSteer = 0.0;
    }

    @Override
    public Controls decide(Observation obs) {
        if (!obs.started()) {
            previousSteer = 0.0;
            return controls(0.0, 0.0, 0.0, 0.0);
        }

        double forward = Math.max(0.0, obs.forwardSpeed());
        double speed = Math.max(0.0, obs.speed());
        double s = wrapS(obs.trackS());

        double predictionTime = 0.09;
        double predictedX = obs.x() + obs.vx() * predictionTime;
        double predictedY = obs.y() + obs.vy() * predictionTime;
        double velocityHeading = speed > 2.5
                ? Math.atan2(obs.vy(), obs.vx()) : obs.heading();
        velocityHeading += obs.yawRate() * predictionTime;

        double localK = Math.abs(interpolate(curvature, s + 8.0));
        double tightness = clamp((localK - 0.025) / 0.045, 0.0, 1.0);
        double lookahead = 6.8 + 0.32 * speed - 1.2 * tightness;
        double aimS = s + speed * predictionTime + lookahead;
        double targetX = spline(px, aimS);
        double targetY = spline(py, aimS);

        double dx = targetX - predictedX;
        double dy = targetY - predictedY;
        double sin = Math.sin(velocityHeading);
        double cos = Math.cos(velocityHeading);
        double localX = dx * cos + dy * sin;
        double localY = -dx * sin + dy * cos;
        double distanceSquared = Math.max(9.0, dx * dx + dy * dy);
        double requestedCurvature = 2.0 * localY / distanceSquared;

        double desiredYaw = Math.max(2.0, forward) * requestedCurvature;
        if (localX < 0.0) {
            desiredYaw = clamp(angle(Math.atan2(dy, dx) - obs.heading()) * 1.8,
                    -1.7, 1.7);
        }

        double grip = obs.onRoad() ? 23.0 : 23.0 * 0.45;
        double yawCapacity = Math.min(Math.max(forward, 0.5) / 5.5,
                Math.min(2.6, 1.12 * grip / Math.max(forward, 1.0)));
        double rawSteer = desiredYaw / Math.max(0.09, yawCapacity);
        rawSteer += 0.08 * (desiredYaw - obs.yawRate())
                / Math.max(0.2, yawCapacity);
        rawSteer = clamp(rawSteer, -1.0, 1.0);

        double steer = clamp(previousSteer
                + clamp(rawSteer - previousSteer, -0.10, 0.10), -1.0, 1.0);
        previousSteer = steer;

        double profileS = s + 1.2 + 0.08 * speed;
        double plannedSpeed = interpolate(speedLimit, profileS);
        double targetSpeed = plannedSpeed;

        double correctionSpeed = Math.sqrt(22.0
                / Math.max(Math.abs(requestedCurvature), 0.0001));
        targetSpeed = Math.min(targetSpeed, correctionSpeed);

        double plannedOffset = interpolate(offset, s);
        double lineError = Math.abs(obs.trackOffset() - plannedOffset);
        if (lineError > 2.0) {
            targetSpeed = Math.min(targetSpeed,
                    Math.max(13.0, 35.0 - 4.0 * (lineError - 2.0)));
        }

        double absoluteOffset = Math.abs(obs.trackOffset());
        if (absoluteOffset > halfWidth - 0.7) {
            targetSpeed = Math.min(targetSpeed, 16.0);
        }
        if (!obs.onRoad()) {
            targetSpeed = Math.min(targetSpeed, 11.0);
        }
        if (localX < 0.0 || Math.abs(obs.headingError()) > 1.1) {
            targetSpeed = Math.min(targetSpeed, 10.0);
        }

        boolean trafficAhead = false;
        int others = Math.min(7, obs.otherCount());
        for (int i = 0; i < others; i++) {
            double gap = obs.otherX(i);
            double side = obs.otherY(i);
            double closing = Math.max(0.0, -obs.otherVx(i));
            double futureSide = side
                    + obs.otherVy(i) * clamp(gap / Math.max(speed, 5.0), 0.0, 0.7);

            if (gap > 0.0 && gap < 12.0 + closing * 1.1
                    && Math.min(Math.abs(side), Math.abs(futureSide)) < 2.9) {
                trafficAhead = true;
                double following = Math.max(0.0, obs.otherSpeed(i))
                        + 0.85 * (gap - 5.0);
                targetSpeed = Math.min(targetSpeed, Math.max(3.0, following));
            }
        }

        // Preserve braking anticipation; reduce the delay after tight apexes.
        double feedForward = 0.0;
        if (targetSpeed >= plannedSpeed - 0.15
                && obs.onRoad() && lineError < 1.7 && !trafficAhead) {
            double h = 4.0;
            double before = interpolate(speedLimit, profileS - h);
            double after = interpolate(speedLimit, profileS + h);
            double metric = interpolate(lineScale, profileS);
            double acceleration = (after * after - before * before)
                    / (4.0 * h * Math.max(0.35, metric));

            if (acceleration > 0.0) {
                double alignment = clamp((1.7 - lineError) / 0.7, 0.0, 1.0);
                feedForward = clamp(acceleration
                        * (0.45 + 0.25 * alignment), 0.0, 6.0);
            } else {
                feedForward = clamp(0.45 * acceleration, -10.0, 0.0);
            }
        }

        double desiredAcceleration = 3.1 * (targetSpeed - forward)
                + feedForward;
        double drag = 0.0071 * forward * forward + 0.4;
        double requiredPower = desiredAcceleration + drag;

        double previewSpeed = interpolate(speedLimit,
                s + Math.max(15.0, speed * 0.85));
        double boost = 0.0;
        double lateralDemand = speed * speed * Math.abs(requestedCurvature);

        // Earlier launch assistance and gentle-exit boost, using only power
        // the ordinary engine cannot supply.
        if (obs.onRoad() && !trafficAhead && obs.boostEnergy() > 0.025
                && speed > 3.0 && Math.abs(steer) < 0.44
                && lateralDemand < 11.5 && lineError < 1.4
                && Math.abs(obs.headingError()) < 0.45
                && previewSpeed > speed + 2.0
                && desiredAcceleration > 1.0) {
            boost = clamp((targetSpeed - speed - 0.8) / 3.0, 0.0, 1.0);
            boost = Math.min(boost,
                    clamp((requiredPower - 15.0) / 9.0, 0.0, 1.0));
        }

        double poweredAcceleration = requiredPower - 9.0 * boost;
        double throttle = 0.0;
        double brake = 0.0;
        if (poweredAcceleration >= 0.0) {
            throttle = clamp(poweredAcceleration / 15.0, 0.0, 1.0);
        } else {
            boost = 0.0;
            brake = clamp(-requiredPower / 30.0, 0.0, 1.0);
        }

        if (forward < 1.0) {
            brake = 0.0;
            throttle = Math.max(throttle, 0.35);
            boost = 0.0;
        }

        return controls(throttle, brake, steer, boost);
    }

    private double geometricCurvature(int i, int stride) {
        int a = wrapIndex(i - stride);
        int c = wrapIndex(i + stride);
        double ax = px[i] - px[a];
        double ay = py[i] - py[a];
        double bx = px[c] - px[i];
        double by = py[c] - py[i];
        double denominator = Math.hypot(ax, ay) * Math.hypot(bx, by)
                * Math.hypot(px[c] - px[a], py[c] - py[a]);
        return denominator > 1e-8
                ? 2.0 * (ax * by - ay * bx) / denominator : 0.0;
    }

    private double interpolate(double[] values, double s) {
        double index = wrapS(s) / spacing;
        int i = Math.min(count - 1, (int) index);
        return lerp(values[i], values[(i + 1) % count], index - i);
    }

    private double spline(double[] values, double s) {
        double index = wrapS(s) / spacing;
        int i = Math.min(count - 1, (int) index);
        double t = index - i;
        double a = values[wrapIndex(i - 1)];
        double b = values[i];
        double c = values[(i + 1) % count];
        double d = values[(i + 2) % count];
        return b + 0.5 * t * (c - a
                + t * (2.0 * a - 5.0 * b + 4.0 * c - d
                + t * (3.0 * (b - c) + d - a)));
    }

    private int wrapIndex(int i) {
        i %= count;
        return i < 0 ? i + count : i;
    }

    private double wrapS(double s) {
        s %= length;
        return s < 0.0 ? s + length : s;
    }

    private static double angle(double a) {
        a %= 2.0 * Math.PI;
        if (a > Math.PI) a -= 2.0 * Math.PI;
        if (a < -Math.PI) a += 2.0 * Math.PI;
        return a;
    }

    private static double lerp(double a, double b, double t) {
        return a + (b - a) * t;
    }

    private static double clamp(double value, double low, double high) {
        if (!Double.isFinite(value)) {
            return low <= 0.0 && high >= 0.0 ? 0.0 : low;
        }
        return Math.max(low, Math.min(high, value));
    }

    private static Controls controls(double throttle, double brake,
                                     double steer, double boost) {
        return new Controls(
                clamp(throttle, 0.0, 1.0),
                clamp(brake, 0.0, 1.0),
                clamp(steer, -1.0, 1.0),
                clamp(boost, 0.0, 1.0));
    }
}
