import botracing.api.*;

public class LateBrakerDriverSol61 implements Driver {
    private int n;
    private double spacing, halfWidth;
    private double[] cx, cy, normalX, normalY;
    private double[] px, py, segment, curvature, limit;
    private double passOffset;
    private int stoppedTicks, reverseTicks;

    @Override
    public void init(TrackInfo map) {
        n = map.sampleCount();
        spacing = map.length() / n;
        halfWidth = map.roadWidth() * 0.5;

        cx = new double[n];
        cy = new double[n];
        normalX = new double[n];
        normalY = new double[n];
        px = new double[n];
        py = new double[n];
        segment = new double[n];
        curvature = new double[n];
        limit = new double[n];

        double[] offset = new double[n];
        double[] nextOffset = new double[n];
        double corridor = Math.max(0.0, halfWidth - 2.05);

        for (int i = 0; i < n; i++) {
            cx[i] = map.x(i);
            cy[i] = map.y(i);
            normalX[i] = -Math.sin(map.heading(i));
            normalY[i] = Math.cos(map.heading(i));
            px[i] = cx[i];
            py[i] = cy[i];
        }

        int stride = Math.max(1, (int) Math.round(2.5 / spacing));
        for (int iteration = 0; iteration < 380; iteration++) {
            for (int i = 0; i < n; i++) {
                int a = wrap(i - stride);
                int b = wrap(i + stride);
                double dx = 0.5 * (px[a] + px[b]) - px[i];
                double dy = 0.5 * (py[a] + py[b]) - py[i];
                double change = dx * normalX[i] + dy * normalY[i];
                nextOffset[i] = clamp(
                        offset[i] + 0.38 * change - 0.0015 * offset[i],
                        -corridor, corridor);
            }
            for (int i = 0; i < n; i++) {
                offset[i] = nextOffset[i];
                px[i] = cx[i] + normalX[i] * offset[i];
                py[i] = cy[i] + normalY[i] * offset[i];
            }
        }

        int span = Math.max(1, (int) Math.round(3.0 / spacing));
        for (int i = 0; i < n; i++) {
            int a = wrap(i - span);
            int b = wrap(i + span);
            double ux = px[i] - px[a];
            double uy = py[i] - py[a];
            double vx = px[b] - px[i];
            double vy = py[b] - py[i];
            double denominator = Math.hypot(ux, uy)
                    * Math.hypot(vx, vy)
                    * Math.hypot(px[b] - px[a], py[b] - py[a]);

            curvature[i] = denominator > 1e-8
                    ? 2.0 * (ux * vy - uy * vx) / denominator : 0.0;

            int j = wrap(i + 1);
            segment[i] = Math.max(0.05,
                    Math.hypot(px[j] - px[i], py[j] - py[i]));

            double k = Math.abs(curvature[i]);
            // Keep a little more reserve where steering transitions are sharp.
            double tightness = clamp((k - 0.035) / 0.045, 0.0, 1.0);
            double lateralBudget = 22.6 - 0.35 * tightness;
            limit[i] = Math.min(55.5,
                    Math.sqrt(lateralBudget / Math.max(0.0001, k)));
        }

        for (int pass = 0; pass < 4; pass++) {
            for (int i = n - 1; i >= 0; i--) {
                int j = wrap(i + 1);
                double averageSquaredSpeed =
                        0.5 * (limit[i] * limit[i] + limit[j] * limit[j]);
                // Braking and aerodynamic drag both slow the car.
                double deceleration = Math.min(34.0,
                        29.0 + 0.0035 * averageSquaredSpeed);
                limit[i] = Math.min(limit[i],
                        Math.sqrt(limit[j] * limit[j]
                                + 2.0 * deceleration * segment[i]));
            }
        }

        passOffset = 0.0;
        stoppedTicks = 0;
        reverseTicks = 0;
    }

    @Override
    public Controls decide(Observation o) {
        if (!o.started()) {
            stoppedTicks = 0;
            reverseTicks = 0;
            return controls(1.0, 0.0, 0.0, 0.0);
        }

        double speed = Math.max(0.0, o.forwardSpeed());
        int seed = wrap((int) Math.floor(o.trackS() / spacing));
        int search = Math.max(8, (int) Math.ceil(16.0 / spacing));
        int nearest = seed;
        double best = Double.POSITIVE_INFINITY;

        for (int d = -search; d <= search; d++) {
            int i = wrap(seed + d);
            double dx = px[i] - o.x();
            double dy = py[i] - o.y();
            double distance = dx * dx + dy * dy;
            if (distance < best) {
                best = distance;
                nearest = i;
            }
        }

        int start = nearest;
        int following = wrap(start + 1);
        double sx = px[following] - px[start];
        double sy = py[following] - py[start];
        double projection = ((o.x() - px[start]) * sx
                + (o.y() - py[start]) * sy)
                / Math.max(1e-8, sx * sx + sy * sy);

        if (projection < 0.0) {
            start = wrap(nearest - 1);
            following = nearest;
            sx = px[following] - px[start];
            sy = py[following] - py[start];
            projection = ((o.x() - px[start]) * sx
                    + (o.y() - py[start]) * sy)
                    / Math.max(1e-8, sx * sx + sy * sy);
        }
        projection = clamp(projection, 0.0, 1.0);

        double safeSpeed = limit[start] * (1.0 - projection)
                + limit[following] * projection;
        double localCurve = curvature[start] * (1.0 - projection)
                + curvature[following] * projection;
        double desiredPass = 0.0;
        double trafficSpeed = 100.0;
        boolean selectedPass = false;

        for (int i = 0; i < o.otherCount(); i++) {
            double x = o.otherX(i);
            double y = o.otherY(i);

            if (!selectedPass && x > 1.0 && x < 34.0
                    && Math.abs(y) < 4.5
                    && o.otherSpeed(i) < speed + 3.0) {
                double side;
                if (Math.abs(passOffset) > 0.7) {
                    side = passOffset > 0.0 ? 1.0 : -1.0;
                } else if (Math.abs(localCurve) > 0.003) {
                    side = localCurve > 0.0 ? 1.0 : -1.0;
                } else {
                    side = y >= 0.0 ? -1.0 : 1.0;
                }
                desiredPass = side
                        * Math.min(2.2, Math.max(0.0, halfWidth - 2.0));
                selectedPass = true;
            }

            // Hold the chosen lane until a rival alongside has cleared.
            if (!selectedPass && Math.abs(x) < 5.0
                    && Math.abs(y) < 4.0 && Math.abs(passOffset) > 0.7) {
                desiredPass = passOffset;
                selectedPass = true;
            }

            if (x > 0.0 && x < 10.0 && Math.abs(y) < 2.65) {
                double closing = Math.max(0.0, -o.otherVx(i));
                if (x < 4.5 + closing * 0.30) {
                    trafficSpeed = Math.min(trafficSpeed,
                            Math.max(3.0,
                                    o.otherSpeed(i) + (x - 4.0) * 1.5));
                }
            }
        }
        passOffset += clamp(desiredPass - passOffset, -0.045, 0.045);

        // Tighter sight lines address the slow, corrective hairpin sectors.
        double tightness = clamp(
                (Math.abs(localCurve) - 0.025) / 0.045, 0.0, 1.0);
        double lookahead = 5.5 + 0.285 * speed - 1.7 * tightness;
        if (!o.onRoad()) {
            lookahead = 6.0 + 0.20 * speed;
        }

        int target = start;
        double travel = lookahead + projection * segment[start];
        int steps = 0;
        while (travel > segment[target] && steps < n - 1) {
            travel -= segment[target];
            target = wrap(target + 1);
            steps++;
        }

        double fraction = clamp(travel / segment[target], 0.0, 1.0);
        int next = wrap(target + 1);
        double tx = px[target] + fraction * (px[next] - px[target]);
        double ty = py[target] + fraction * (py[next] - py[target]);
        double nx = normalX[target] * (1.0 - fraction)
                + normalX[next] * fraction;
        double ny = normalY[target] * (1.0 - fraction)
                + normalY[next] * fraction;
        double centerX = cx[target] * (1.0 - fraction) + cx[next] * fraction;
        double centerY = cy[target] * (1.0 - fraction) + cy[next] * fraction;
        double originalOffset = (tx - centerX) * nx + (ty - centerY) * ny;
        double allowed = Math.max(0.0, halfWidth - 1.65);
        double shifted = clamp(originalOffset + passOffset, -allowed, allowed);
        tx += nx * (shifted - originalOffset);
        ty += ny * (shifted - originalOffset);

        // Predict orientation as well as position. Translating alone biases
        // pure pursuit toward excessive inside steering in tight corners.
        double predictionTime = 0.05;
        double predictedHeading = o.heading() + o.yawRate() * predictionTime;
        double cos = Math.cos(predictedHeading);
        double sin = Math.sin(predictedHeading);
        double predictedX = o.x() + o.vx() * predictionTime;
        double predictedY = o.y() + o.vy() * predictionTime;
        double dx = tx - predictedX;
        double dy = ty - predictedY;
        double forward = dx * cos + dy * sin;
        double right = -dx * sin + dy * cos;
        double distanceSquared = Math.max(12.0,
                forward * forward + right * right);

        double desiredYaw = Math.max(3.0, speed)
                * 2.0 * right / distanceSquared;
        double slipAngle = Math.atan2(o.lateralSpeed(), Math.max(5.0, speed));
        desiredYaw -= 0.75 * slipAngle;

        double yawCapacity = Math.min(
                Math.min(Math.max(speed, 1.0) / 5.5, 2.6),
                25.76 / Math.max(speed, 1.0));
        double steering = desiredYaw / Math.max(0.18, yawCapacity);
        steering += 0.075 * (desiredYaw - o.yawRate())
                / Math.max(0.3, yawCapacity);

        if (forward < 0.0 && speed < 8.0) {
            steering = clamp(Math.atan2(right, forward) * 1.6, -1.0, 1.0);
        }

        double slip = Math.abs(o.lateralSpeed());
        if (slip > 2.5) {
            safeSpeed = Math.min(safeSpeed,
                    Math.max(10.0, speed - 1.2 * (slip - 2.5)));
        }

        double edge = Math.abs(o.trackOffset());
        if (edge > halfWidth - 0.65) {
            safeSpeed = Math.min(safeSpeed, 24.0);
        }
        if (!o.onRoad()) {
            safeSpeed = Math.min(safeSpeed, 15.0);
        }
        safeSpeed = Math.min(safeSpeed, trafficSpeed);

        int preview = start;
        double remaining = speed * 0.08 + projection * segment[start];
        int previewSteps = 0;
        while (remaining > segment[preview] && previewSteps < n - 1) {
            remaining -= segment[preview];
            preview = wrap(preview + 1);
            previewSteps++;
        }
        double previewFraction = clamp(
                remaining / segment[preview], 0.0, 1.0);
        double previewLimit = limit[preview] * (1.0 - previewFraction)
                + limit[wrap(preview + 1)] * previewFraction;
        safeSpeed = Math.min(safeSpeed, previewLimit);

        double error = safeSpeed - speed;
        double throttle;
        double brake;

        if (error < -0.25) {
            throttle = 0.0;
            brake = clamp((-error - 0.10) / 1.35, 0.0, 1.0);
        } else {
            double maintenance = (0.0071 * speed * speed + 0.4) / 15.0;
            throttle = clamp(maintenance + error * 0.70, 0.0, 1.0);
            brake = 0.0;
        }

        double boost = 0.0;
        double lateralDemand = Math.max(
                speed * speed * Math.abs(localCurve),
                speed * Math.abs(desiredYaw));
        boolean straight = Math.abs(steering) < 0.60
                && Math.abs(localCurve) < 0.012
                && lateralDemand < 15.0
                && Math.abs(o.headingError()) < 0.20
                && edge < halfWidth - 1.1
                && slip < 1.5;

        if (straight && error > 2.2 && speed > 4.0
                && trafficSpeed > speed + 4.0
                && o.boostEnergy() > 0.015 && brake == 0.0) {
            boost = 1.0;
            throttle = 1.0;
        }

        if (speed < 1.1 && o.tick() > 300) {
            stoppedTicks++;
        } else {
            stoppedTicks = 0;
        }
        if (stoppedTicks > 115 && reverseTicks == 0) {
            reverseTicks = 48;
            stoppedTicks = 0;
        }
        if (reverseTicks > 0) {
            reverseTicks--;
            return controls(0.0, 0.65, -steering, 0.0);
        }

        return controls(throttle, brake, steering, boost);
    }

    private int wrap(int i) {
        int result = i % n;
        return result < 0 ? result + n : result;
    }

    private static double clamp(double value, double low, double high) {
        if (!Double.isFinite(value)) {
            return low;
        }
        return Math.max(low, Math.min(high, value));
    }

    private static Controls controls(
            double throttle, double brake, double steering, double boost) {
        return new Controls(
                clamp(throttle, 0.0, 1.0),
                clamp(brake, 0.0, 1.0),
                clamp(steering, -1.0, 1.0),
                clamp(boost, 0.0, 1.0));
    }
}
