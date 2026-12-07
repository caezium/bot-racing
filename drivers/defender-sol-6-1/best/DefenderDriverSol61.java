import botracing.api.*;

public class DefenderDriverSol61 implements Driver {
    private int n;
    private double spacing, halfWidth, maxOffset;
    private double[] cx, cy, nx, ny, offset, px, py;
    private double[] curvature, limit, segment;
    private double defensiveShift;
    private int threatTicks;

    public void init(TrackInfo map) {
        n = map.sampleCount();
        spacing = map.length() / n;
        halfWidth = map.roadWidth() * 0.5;
        maxOffset = Math.max(0, halfWidth - 2.15);

        cx = new double[n];
        cy = new double[n];
        nx = new double[n];
        ny = new double[n];
        offset = new double[n];
        px = new double[n];
        py = new double[n];
        curvature = new double[n];
        limit = new double[n];
        segment = new double[n];

        for (int i = 0; i < n; i++) {
            cx[i] = map.x(i);
            cy[i] = map.y(i);
            nx[i] = -Math.sin(map.heading(i));
            ny[i] = Math.cos(map.heading(i));
        }

        double[] next = new double[n];
        double[] scales = {8, 4, 2, 1};
        for (double scale : scales) {
            int step = Math.max(1, (int) Math.round(scale / spacing));
            step = Math.min(step, Math.max(1, n / 8));
            for (int iteration = 0; iteration < 180; iteration++) {
                rebuildLine();
                for (int i = 0; i < n; i++) {
                    int a = wrap(i - step), b = wrap(i + step);
                    int aa = wrap(i - 2 * step), bb = wrap(i + 2 * step);
                    double dx = 4 * (px[a] + px[b]) - px[aa] - px[bb] - 6 * px[i];
                    double dy = 4 * (py[a] + py[b]) - py[aa] - py[bb] - 6 * py[i];
                    double sx = px[a] + px[b] - 2 * px[i];
                    double sy = py[a] + py[b] - 2 * py[i];
                    double change = 0.08 * (dx * nx[i] + dy * ny[i])
                            + 0.008 * (sx * nx[i] + sy * ny[i]);
                    next[i] = clamp(offset[i] + change, -maxOffset, maxOffset);
                }
                double[] swap = offset;
                offset = next;
                next = swap;
            }
        }
        rebuildLine();

        int span = Math.max(1, (int) Math.round(3 / spacing));
        for (int i = 0; i < n; i++) {
            int a = wrap(i - span), b = wrap(i + span);
            double ax = px[i] - px[a], ay = py[i] - py[a];
            double bx = px[b] - px[i], by = py[b] - py[i];
            double chord = Math.hypot(px[b] - px[a], py[b] - py[a]);
            double denominator = Math.hypot(ax, ay) * Math.hypot(bx, by) * chord;
            curvature[i] = denominator > 1e-8
                    ? 2 * (ax * by - ay * bx) / denominator : 0;
            int j = wrap(i + 1);
            segment[i] = Math.max(0.05, Math.hypot(px[j] - px[i], py[j] - py[i]));
        }

        int spread = Math.max(1, (int) Math.round(2 / spacing));
        for (int i = 0; i < n; i++) {
            double k = Math.abs(curvature[i]);
            k = Math.max(k, 0.94 * Math.abs(curvature[wrap(i - spread)]));
            k = Math.max(k, 0.94 * Math.abs(curvature[wrap(i + spread)]));
            limit[i] = Math.min(53, Math.sqrt(21.0 / Math.max(k, 0.0001)));
        }

        // Keep the useful acceleration headroom for boost and corner exits.
        // A drag-limited envelope would unnecessarily suppress both.
        for (int pass = 0; pass < 4; pass++) {
            for (int i = n - 1; i >= 0; i--) {
                int j = wrap(i + 1);
                limit[i] = Math.min(limit[i],
                        Math.sqrt(limit[j] * limit[j] + 44 * segment[i]));
            }
            for (int i = 0; i < n; i++) {
                int j = wrap(i + 1);
                limit[j] = Math.min(limit[j],
                        Math.sqrt(limit[i] * limit[i] + 21 * segment[i]));
            }
        }
    }

    public Controls decide(Observation obs) {
        if (!obs.started()) {
            defensiveShift = 0;
            threatTicks = 0;
            return controls(0, 0, 0, 0);
        }

        double speed = Math.max(0, obs.forwardSpeed());
        int base = wrap((int) Math.floor(obs.trackS() / spacing));

        boolean threatened = false;
        boolean alongside = false;
        for (int i = 0; i < obs.otherCount(); i++) {
            double gap = obs.otherGap(i);
            if (gap < 0 && gap > -15
                    && Math.abs(obs.otherY(i)) < halfWidth * 2 + 2) {
                threatened = true;
            }
            if (Math.abs(obs.otherX(i)) < 5.5 && Math.abs(obs.otherY(i)) < 4.5) {
                alongside = true;
            }
        }
        if (threatened) threatTicks = 36;
        else if (threatTicks > 0) threatTicks--;

        double bend = 0, strongest = 0;
        for (int i = 0; i < 16; i++) {
            double d = Observation.aheadDistance(i);
            if (d < 15 || d > 80) continue;
            double k = obs.aheadCurvature(i);
            double weight = Math.abs(k) / (1 + d / 65);
            if (weight > strongest) {
                strongest = weight;
                bend = k;
            }
        }

        double wantedShift = 0;
        if (threatTicks > 0 && Math.abs(bend) > 0.0035 && !alongside) {
            double inside = Math.copySign(Math.max(0, halfWidth - 2.5), bend);
            double reference = offset[wrap(base + (int) Math.round(22 / spacing))];
            wantedShift = clamp(inside - reference, -1.65, 1.65);
            if (wantedShift * bend < 0) wantedShift = 0;
        }

        // Do not initiate a blocking move or return across an overlapping car.
        if (!alongside) {
            defensiveShift += clamp(wantedShift - defensiveShift,
                    -1.05 / 60, 1.05 / 60);
        }

        int search = Math.max(5, (int) Math.ceil(24 / spacing));
        double best = Double.POSITIVE_INFINITY;
        int nearest = base;
        double fraction = 0, nearestX = 0, nearestY = 0;

        for (int q = -search; q <= search; q++) {
            int i = wrap(base + q), j = wrap(i + 1);
            double ix = lineX(i), iy = lineY(i);
            double dx = lineX(j) - ix, dy = lineY(j) - iy;
            double den = dx * dx + dy * dy;
            double f = den > 1e-8
                    ? clamp(((obs.x() - ix) * dx + (obs.y() - iy) * dy) / den, 0, 1)
                    : 0;
            double tx = ix + f * dx, ty = iy + f * dy;
            double ex = obs.x() - tx, ey = obs.y() - ty;
            double distance = ex * ex + ey * ey;
            if (distance < best) {
                best = distance;
                nearest = i;
                fraction = f;
                nearestX = tx;
                nearestY = ty;
            }
        }

        double targetSpeed = limit[nearest];
        double travelled = 0;
        int scan = nearest;
        for (int count = 0; count < n && travelled < 180; count++) {
            double available = Math.max(0, travelled - speed * 0.16 - 1);
            targetSpeed = Math.min(targetSpeed,
                    Math.sqrt(limit[scan] * limit[scan] + 44 * available));
            travelled += segment[scan];
            scan = wrap(scan + 1);
        }

        // Shifted lines can tighten the radius: retain additional grip reserve.
        if (Math.abs(defensiveShift) > 0.2) {
            targetSpeed *= 0.97;
            double defensiveCap = 53;
            for (int i = 0; i < 16; i++) {
                double d = Observation.aheadDistance(i);
                if (d > 100) break;
                double k = Math.abs(obs.aheadCurvature(i));
                double radius = 1 / Math.max(k, 0.0001);
                double innerRadius = Math.max(3, radius - maxOffset);
                defensiveCap = Math.min(defensiveCap,
                        Math.sqrt(19.5 * innerRadius
                                + 40 * Math.max(0, d - speed * 0.18 - 2)));
            }
            targetSpeed = Math.min(targetSpeed, defensiveCap);
        }

        double remaining = 5 + 0.31 * speed;
        int targetIndex = nearest;
        double targetFraction = fraction;
        double tx = nearestX, ty = nearestY;
        for (int count = 0; count < n; count++) {
            int j = wrap(targetIndex + 1);
            double ax = lineX(targetIndex), ay = lineY(targetIndex);
            double bx = lineX(j), by = lineY(j);
            double distance = Math.hypot(bx - ax, by - ay);
            double available = distance * (1 - targetFraction);
            if (remaining <= available && distance > 1e-8) {
                double f = targetFraction + remaining / distance;
                tx = ax + f * (bx - ax);
                ty = ay + f * (by - ay);
                break;
            }
            remaining -= available;
            targetIndex = j;
            targetFraction = 0;
            tx = bx;
            ty = by;
        }

        double delay = 0.11;
        double predictedX = obs.x() + obs.vx() * delay;
        double predictedY = obs.y() + obs.vy() * delay;
        double predictedHeading = obs.heading() + obs.yawRate() * delay;
        double dx = tx - predictedX, dy = ty - predictedY;
        double distance = Math.max(2, Math.hypot(dx, dy));
        double slip = Math.atan2(obs.lateralSpeed(), Math.max(5, speed));
        double angle = normalize(Math.atan2(dy, dx) - predictedHeading - 0.55 * slip);
        double desiredYaw = 2 * Math.max(3, speed) * Math.sin(angle) / distance;
        double yawCapacity = Math.min(Math.max(speed, 1) / 5.5,
                Math.min(2.6, 25.76 / Math.max(speed, 1)));
        double steering = desiredYaw / Math.max(0.15, yawCapacity);

        boolean recovering = false;
        double edge = Math.abs(obs.trackOffset());
        if (!obs.onRoad()) {
            targetSpeed = Math.min(targetSpeed, 17);
            recovering = true;
        } else if (edge > halfWidth - 0.6) {
            targetSpeed = Math.min(targetSpeed, 24);
            recovering = true;
        }

        // Centerline heading error includes legitimate racing-line geometry.
        // Use line-relative alignment before imposing the recovery speed cap.
        int tangentEnd = wrap(nearest + Math.max(1, (int) Math.round(3 / spacing)));
        double lineHeading = Math.atan2(
                lineY(tangentEnd) - lineY(nearest),
                lineX(tangentEnd) - lineX(nearest));
        double lineError = Math.abs(normalize(obs.heading() + slip - lineHeading));
        if (Math.abs(obs.headingError()) > 0.65 && lineError > 0.55) {
            targetSpeed = Math.min(targetSpeed, 19);
            recovering = true;
        }
        if (Math.abs(obs.lateralSpeed()) > 5) {
            targetSpeed = Math.min(targetSpeed, Math.max(16, speed - 3));
            recovering = true;
        }

        boolean following = false;
        for (int i = 0; i < obs.otherCount(); i++) {
            double x = obs.otherX(i), y = obs.otherY(i);
            if (x > 0 && x < 17 && Math.abs(y) < 2.7) {
                double closing = -obs.otherVx(i);
                double gap = Math.max(0, x - 3);
                if (gap < 3 + Math.max(0, closing) * 0.55) {
                    targetSpeed = Math.min(targetSpeed,
                            Math.max(5, obs.otherSpeed(i) + (gap - 4) * 0.9));
                    following = true;
                }
            }
        }

        double error = targetSpeed - speed;
        double drag = 0.0071 * speed * speed + 0.4;
        // Stronger exit response without the previous attempt's braking feedforward.
        double gain = error > 0 ? 4.0 : 3.1;
        double acceleration = clamp(gain * error, -30, 15);
        double throttle = clamp((acceleration + drag) / 15, 0, 1);
        double brake = clamp((-acceleration - drag) / 30, 0, 1);
        if (brake > 0) throttle = 0;

        double boost = 0;
        if (!recovering && !following && obs.onRoad()
                && obs.boostEnergy() > 0.06
                && targetSpeed > speed + 2.5 && speed > 12
                && Math.abs(steering) < 0.30
                && Math.abs(obs.trackOffset()) < halfWidth - 2
                && !alongside && brake == 0) {
            boost = clamp((targetSpeed - speed - 2) / 5, 0, 1);
            throttle = 1;
        }
        return controls(throttle, brake, steering, boost);
    }

    private void rebuildLine() {
        for (int i = 0; i < n; i++) {
            px[i] = cx[i] + nx[i] * offset[i];
            py[i] = cy[i] + ny[i] * offset[i];
        }
    }

    private double lineX(int i) {
        double d = clamp(offset[i] + defensiveShift, -maxOffset, maxOffset);
        return cx[i] + nx[i] * d;
    }

    private double lineY(int i) {
        double d = clamp(offset[i] + defensiveShift, -maxOffset, maxOffset);
        return cy[i] + ny[i] * d;
    }

    private int wrap(int i) {
        int result = i % n;
        return result < 0 ? result + n : result;
    }

    private static double normalize(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    private static double clamp(double value, double low, double high) {
        if (!Double.isFinite(value)) return low <= 0 && high >= 0 ? 0 : low;
        return Math.max(low, Math.min(high, value));
    }

    private static Controls controls(double throttle, double brake,
                                     double steering, double boost) {
        return new Controls(clamp(throttle, 0, 1), clamp(brake, 0, 1),
                clamp(steering, -1, 1), clamp(boost, 0, 1));
    }
}
