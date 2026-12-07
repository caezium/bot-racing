import botracing.api.*;

public class DefenderDriver implements Driver {
    private static final double DT = 1.0 / 60.0;
    private static final double TOP_SPEED = 54.5;
    private static final double MAX_COVER = 1.55;

    private int n;
    private int curvatureSpan;
    private double length, ds, halfWidth, lineLimit;
    private double[] centerX, centerY, centerK, normalX, normalY;
    private Line line;
    private double cover;
    private boolean defending;

    private static final class Line {
        final double[] x, y, offset, heading, curvature, step, speed;
        double estimate;

        Line(int count) {
            x = new double[count];
            y = new double[count];
            offset = new double[count];
            heading = new double[count];
            curvature = new double[count];
            step = new double[count];
            speed = new double[count];
        }
    }

    @Override
    public void init(TrackInfo map) {
        n = map.sampleCount();
        length = map.length();
        ds = length / n;
        halfWidth = 0.5 * map.roadWidth();
        lineLimit = Math.max(0.0, Math.min(0.70 * halfWidth, halfWidth - 1.85));
        curvatureSpan = Math.min(Math.max(1, (int) Math.round(2.3 / ds)),
                                 Math.max(1, (n - 1) / 4));

        centerX = map.xs();
        centerY = map.ys();
        centerK = map.curvatures();
        double[] headings = map.headings();
        normalX = new double[n];
        normalY = new double[n];
        for (int i = 0; i < n; i++) {
            normalX[i] = -Math.sin(headings[i]);
            normalY[i] = Math.cos(headings[i]);
        }

        cover = 0.0;
        defending = false;
        line = new Line(n);
        evaluate(line);
        if (n < 8 || lineLimit < 0.10) {
            return;
        }

        double[] offsets = planOffsets();
        Line trial = new Line(n);
        for (int candidate = 0; candidate < 2; candidate++) {
            double scale = candidate == 0 ? 0.68 : 1.0;
            for (int i = 0; i < n; i++) {
                trial.offset[i] = scale * offsets[i];
            }
            evaluate(trial);
            if (trial.estimate + 0.08 < line.estimate) {
                Line old = line;
                line = trial;
                trial = old;
            }
        }

        refineLine(trial);
    }

    private double[] planOffsets() {
        int m = Math.max(8, Math.min(n, (int) Math.round(length / 6.0)));
        double h = length / m;
        double invH2 = 1.0 / (h * h);
        double[] k = new double[m];
        double[] diagonal = new double[m];
        double[] weight = new double[m];
        double maxWeight = 1.0;
        double maxRow = 0.0;

        for (int i = 0; i < m; i++) {
            double s = i * h;
            k[i] = 0.25 * (sample(centerK, s - 0.4 * h)
                    + 2.0 * sample(centerK, s) + sample(centerK, s + 0.4 * h));
            diagonal[i] = k[i] * k[i] - 2.0 * invH2;
            weight[i] = 1.0 + Math.min(1.0, 14.0 * Math.abs(k[i]));
            maxWeight = Math.max(maxWeight, weight[i]);
            maxRow = Math.max(maxRow, Math.abs(diagonal[i]) + 2.0 * invH2);
        }

        double positionPenalty = 0.0000026;
        double slopePenalty = 0.00019 * invH2;
        double descent = 0.94 / (maxWeight * maxRow * maxRow
                + positionPenalty + 4.0 * slopePenalty);
        double[] result = new double[m];
        double[] trial = new double[m];
        double[] residual = new double[m];
        double[] gradientBuffer = new double[m];

        for (int pass = 0; pass < 260; pass++) {
            for (int i = 0; i < m; i++) {
                int p = i == 0 ? m - 1 : i - 1;
                int q = i + 1 == m ? 0 : i + 1;
                residual[i] = weight[i] * (k[i] + diagonal[i] * trial[i]
                        + invH2 * (trial[p] + trial[q]));
            }

            // Compute every gradient from the same iterate before changing it.
            for (int i = 0; i < m; i++) {
                int p = i == 0 ? m - 1 : i - 1;
                int q = i + 1 == m ? 0 : i + 1;
                gradientBuffer[i] = diagonal[i] * residual[i]
                        + invH2 * (residual[p] + residual[q])
                        + positionPenalty * trial[i]
                        + slopePenalty * (2.0 * trial[i] - trial[p] - trial[q]);
            }

            int phase = pass % 65;
            double momentum = phase / (phase + 3.0);
            for (int i = 0; i < m; i++) {
                double next = clamp(trial[i] - descent * gradientBuffer[i],
                                    -0.96 * lineLimit, 0.96 * lineLimit);
                trial[i] = next + momentum * (next - result[i]);
                result[i] = next;
            }
        }

        double[] offsets = new double[n];
        for (int i = 0; i < n; i++) {
            double z = (double) i * m / n;
            int j = (int) z;
            double t = z - j;
            double a = result[wrapIndex(j - 1, m)];
            double b = result[j];
            double c = result[wrapIndex(j + 1, m)];
            double d = result[wrapIndex(j + 2, m)];
            double cubic = b + 0.5 * t * (c - a + t * (2.0 * a - 5.0 * b
                    + 4.0 * c - d + t * (3.0 * b - a - 3.0 * c + d)));
            offsets[i] = clamp(cubic, -lineLimit, lineLimit);
        }
        return offsets;
    }

    private void refineLine(Line trial) {
        double[] seed = line.offset.clone();
        double maxShift = Math.min(1.15, 0.34 * lineLimit);
        // Use broad changes first, then smaller apex adjustments.
        for (int pass = 0; pass < 2; pass++) {
            double radius = pass == 0 ? 31.0 : 21.0;
            double amplitudeLimit = Math.min(pass == 0 ? 0.76 : 0.48,
                                             (pass == 0 ? 0.24 : 0.16) * lineLimit);
            int sites = Math.max(1, Math.min(72,
                    (int) Math.round(length / (pass == 0 ? 23.0 : 18.0))));
            int span = Math.min((n - 1) / 2, (int) Math.floor(radius / ds));
            double[] shape = new double[span + 1];
            for (int j = 0; j <= span; j++) {
                double z = j * ds / radius;
                double w = Math.max(0.0, 1.0 - z * z);
                shape[j] = w * w * w;
            }

            for (int site = 0; site < sites; site++) {
                double phase = pass == 0 ? 0.0 : 0.5;
                int anchor = wrapIndex((int) Math.round((site + phase) * n / sites), n);
                double s = anchor * ds;
                double peak = 0.0;
                for (int j = -2; j <= 2; j++) {
                    peak = Math.max(peak, Math.abs(sample(centerK, s + 0.4 * radius * j)));
                }
                if (peak < 0.009) {
                    continue;
                }

                for (int sign = -1; sign <= 1; sign += 2) {
                    double amplitude = amplitudeLimit;
                    for (int j = -span; j <= span; j++) {
                        double w = shape[Math.abs(j)];
                        if (w == 0.0) {
                            continue;
                        }
                        int i = wrapIndex(anchor + j, n);
                        double bound = Math.min(lineLimit, sign * seed[i] + maxShift);
                        amplitude = Math.min(amplitude, (bound - sign * line.offset[i]) / w);
                    }
                    if (amplitude < 0.12) {
                        continue;
                    }

                    for (int i = 0; i < n; i++) {
                        trial.offset[i] = line.offset[i];
                    }
                    for (int j = -span; j <= span; j++) {
                        int i = wrapIndex(anchor + j, n);
                        trial.offset[i] += sign * amplitude * shape[Math.abs(j)];
                    }
                    evaluate(trial);
                    if (trial.estimate + 0.006 < line.estimate) {
                        Line old = line;
                        line = trial;
                        trial = old;
                    }
                }
            }
        }
    }

    private void evaluate(Line path) {
        for (int i = 0; i < n; i++) {
            path.x[i] = centerX[i] + normalX[i] * path.offset[i];
            path.y[i] = centerY[i] + normalY[i] * path.offset[i];
        }

        int span = curvatureSpan;
        for (int i = 0; i < n; i++) {
            int p = wrapIndex(i - span, n);
            int q = wrapIndex(i + span, n);
            int next = i + 1 == n ? 0 : i + 1;
            path.heading[i] = Math.atan2(path.y[q] - path.y[p], path.x[q] - path.x[p]);
            path.step[i] = clamp(Math.hypot(path.x[next] - path.x[i],
                                          path.y[next] - path.y[i]), 0.35 * ds, 2.0 * ds);
        }

        double distance = 0.0;
        for (int j = -span; j < span; j++) {
            distance += path.step[wrapIndex(j, n)];
        }
        for (int i = 0; i < n; i++) {
            int p = wrapIndex(i - span, n);
            int q = wrapIndex(i + span, n);
            path.curvature[i] = angle(path.heading[q] - path.heading[p])
                    / Math.max(0.01, distance);
            distance += path.step[q] - path.step[p];
        }

        double cost = 0.0;
        for (int i = 0; i < n; i++) {
            double peak = Math.abs(path.curvature[i]);
            for (int j = 1; j <= span; j++) {
                peak = Math.max(peak, Math.abs(path.curvature[wrapIndex(i - j, n)]));
                peak = Math.max(peak, Math.abs(path.curvature[wrapIndex(i + j, n)]));
            }
            // Leave extra steering headroom at the sharpest bends.
            double gripBudget = 20.3 - 0.65 * clamp((peak - 0.026) / 0.054, 0.0, 1.0);
            path.speed[i] = clamp(gripBudget / Math.max(0.0001, peak),
                                  64.0, TOP_SPEED * TOP_SPEED);

            int next = i + 1 == n ? 0 : i + 1;
            double slope = Math.abs(path.offset[next] - path.offset[i]) / ds;
            double excess = Math.max(0.0, slope - 0.22);
            cost += 0.28 * Math.abs(path.curvature[next] - path.curvature[i])
                    + 0.15 * ds * excess * excess;
        }

        // Braking envelope in squared speed, propagated across the start line.
        for (int pass = 0; pass < 2; pass++) {
            for (int i = n - 1; i >= 0; i--) {
                int next = i + 1 == n ? 0 : i + 1;
                double lateral = Math.abs(path.curvature[i])
                        * Math.min(path.speed[i], path.speed[next]);
                double decel = 20.0 - 1.7 * clamp(lateral / 20.0, 0.0, 1.0);
                path.speed[i] = Math.min(path.speed[i],
                        path.speed[next] + 2.0 * decel * path.step[i]);
            }
        }

        double v2 = 0.0;
        for (int i = 0; i < n; i++) {
            int next = i + 1 == n ? 0 : i + 1;
            double acceleration = Math.max(1.1, 16.4 - 0.0071 * v2);
            double end2 = Math.min(path.speed[next], v2 + 2.0 * acceleration * path.step[i]);
            cost += 2.0 * path.step[i] / Math.max(1.0, Math.sqrt(v2) + Math.sqrt(end2));
            v2 = end2;
        }
        path.estimate = cost;
        for (int i = 0; i < n; i++) {
            path.speed[i] = Math.sqrt(path.speed[i]);
        }
    }

    @Override
    public Controls decide(Observation obs) {
        if (!obs.started()) {
            return new Controls(0.0, 0.0, 0.0, 0.0);
        }

        double s = wrapS(obs.trackS());
        double forward = Math.max(0.0, obs.forwardSpeed());
        double lateral = obs.lateralSpeed();
        double roadOffset = obs.trackOffset();
        double roadError = angle(obs.headingError());
        double roadSideSpeed = obs.forwardSpeed() * Math.sin(roadError)
                + lateral * Math.cos(roadError);
        double room = halfWidth - Math.abs(roadOffset);
        double predictedRoom = halfWidth - Math.abs(roadOffset + 0.42 * roadSideSpeed);
        double outward = (roadOffset >= 0.0 ? 1.0 : -1.0) * roadSideSpeed;

        // Keep projection on the local branch, including through hairpins.
        int anchor = (int) (s / ds);
        int range = Math.min(n / 2, Math.max(2, (int) Math.ceil(8.0 / ds)));
        double best = Double.POSITIVE_INFINITY;
        double at = s;
        double px = obs.x();
        double py = obs.y();
        double dxBest = 0.0;
        double dyBest = 0.0;
        for (int j = -range; j <= range; j++) {
            int i = wrapIndex(anchor + j, n);
            int next = i + 1 == n ? 0 : i + 1;
            double dx = line.x[next] - line.x[i];
            double dy = line.y[next] - line.y[i];
            double rx = px - line.x[i];
            double ry = py - line.y[i];
            double t = clamp((rx * dx + ry * dy) / Math.max(0.001, dx * dx + dy * dy),
                             0.0, 1.0);
            rx -= t * dx;
            ry -= t * dy;
            double separation = rx * rx + ry * ry;
            if (separation < best) {
                best = separation;
                at = (i + t) * ds;
                dxBest = rx;
                dyBest = ry;
            }
        }

        double pathHeading = sampleHeading(at);
        double pathError = angle(obs.heading() - pathHeading);
        double cross = -Math.sin(pathHeading) * dxBest + Math.cos(pathHeading) * dyBest;
        double previousCover = cover;
        updateCover(obs, s, at, room, predictedRoom, forward);
        double coverRate = (cover - previousCover) / DT;

        double recovery = clamp((1.35 - room) / 1.6, 0.0, 1.0);
        if (outward > 0.65) {
            recovery = Math.max(recovery, clamp((1.0 - predictedRoom) / 1.7, 0.0, 0.65));
        }
        if (!obs.onRoad()) {
            recovery = Math.max(recovery, 0.80);
        }

        double trackingError = pathError + recovery * angle(roadError - pathError);
        double lateralError = (1.0 - recovery) * (cross - cover) + recovery * roadOffset;
        double localK = sample(line.curvature, at);
        double previewK = sample(line.curvature, at + 1.0 + 0.16 * forward);
        localK /= clamp(1.0 - localK * cover, 0.80, 1.20);
        previewK /= clamp(1.0 - previewK * cover, 0.80, 1.20);
        localK += recovery * (sample(centerK, s) - localK);
        previewK += recovery * (sample(centerK, s + 1.0 + 0.15 * forward) - previewK);

        double lateralVelocity = obs.forwardSpeed() * Math.sin(trackingError)
                + lateral * Math.cos(trackingError);
        double predictedCross = lateralError + 0.10 * lateralVelocity;
        double predictedHeading = trackingError
                + 0.10 * (obs.yawRate() - forward * localK);
        double intercept = Math.atan2(-1.65 * predictedCross
                + 0.72 * coverRate * (1.0 - recovery) - 0.45 * lateral,
                Math.max(6.0, forward));
        intercept = clamp(intercept, -0.60, 0.60);
        double desiredYaw = forward * previewK
                + 3.8 * clamp(angle(intercept - predictedHeading), -1.25, 1.25);
        double grip = obs.onRoad() ? 23.0 : 0.45 * 23.0;
        double yawCapacity = Math.min(forward / 5.5,
                Math.min(2.6, 1.12 * grip / Math.max(1.0, forward)));
        double steer = desiredYaw / Math.max(0.17, yawCapacity);

        double refS = at + 0.8 + 0.15 * forward;
        double nowLimit = sample(line.speed, at);
        double profileTarget = Math.min(nowLimit + 0.95, sample(line.speed, refS));
        double before = sample(line.speed, refS - 2.5);
        double after = sample(line.speed, refS + 2.5);
        double distanceScale = clamp(sample(line.step, refS) / ds, 0.55, 1.55);
        double profileAccel = (after * after - before * before) / (10.0 * distanceScale);
        double feedForward;
        if (profileAccel < 0.0) {
            feedForward = 0.40 * clamp(profileAccel, -22.0, 0.0)
                    * clamp((forward - profileTarget + 3.0) / 3.0, 0.0, 1.0);
        } else {
            feedForward = 0.55 * clamp(profileAccel, 0.0, 7.0);
        }

        double target = profileTarget - Math.min(2.2, 0.35 * Math.abs(coverRate)
                + 14.0 * Math.abs(localK * cover));

        if (outward > 0.5 && predictedRoom < 1.45) {
            target = Math.min(target, clamp(23.0 + 5.5 * predictedRoom, 10.0, 32.0));
        }
        if (room < 1.15) {
            target = Math.min(target, 17.0 + 7.0 * Math.max(0.0, room));
        }
        if (!obs.onRoad()) {
            target = Math.min(target, 12.0);
        }
        if (Math.abs(trackingError) > 0.38) {
            target = Math.min(target, clamp(27.0 - 19.0 * Math.abs(trackingError), 8.0, 22.0));
        }
        if (target < profileTarget - 0.25 || Math.abs(steer) > 0.86
                || Math.abs(lateral) > 1.25 || recovery > 0.0) {
            feedForward = Math.min(0.0, feedForward);
        }
        target = Math.max(8.0, target);

        double drag = 0.4 + 0.0071 * forward * forward;
        if (!obs.onRoad()) {
            drag += 0.55 * forward;
        }
        double effort = drag + feedForward + 5.4 * (target - forward);
        double throttle = clamp(effort / 15.0, 0.0, 1.0);
        double brake = forward > 3.0 ? clamp(-effort / 30.0, 0.0, 1.0) : 0.0;

        boolean stableDefense = Math.abs(cover) < 0.30 && Math.abs(coverRate) < 0.25
                && Math.abs(previewK) < 0.009;
        double boost = 0.0;
        if (obs.onRoad() && obs.boostEnergy() > 0.025 && effort > 15.0
                && forward > 4.0 && room > 1.75 && predictedRoom > 1.55
                && Math.abs(trackingError) < 0.13 && Math.abs(lateral) < 1.5
                && Math.abs(steer) < 0.62 && feedForward > -2.5
                && (!defending || stableDefense)) {
            double future = sample(line.speed, at + 8.0 + 0.50 * obs.speed());
            if (target > forward + 0.65 && future > forward + 2.5) {
                boost = clamp((effort - 15.0) / 9.0, 0.0, 1.0);
            }
        }
        return new Controls(throttle, brake, clamp(steer, -1.0, 1.0), boost);
    }

    private void updateCover(Observation obs, double s, double at,
                             double room, double predictedRoom, double forward) {
        int count = obs.otherCount();
        double threatLimit = defending ? 16.5 : 15.0;
        boolean threat = false;
        for (int i = 0; i < count; i++) {
            double gap = obs.otherGap(i);
            if (gap < 0.0 && gap >= -threatLimit && obs.otherX(i) < 1.0) {
                threat = true;
                break;
            }
        }
        defending = threat;

        double baseOffset = sample(line.offset, at);
        double desired = 0.0;
        if (threat && obs.onRoad() && room > 1.55 && predictedRoom > 1.30 && forward > 7.0) {
            double maxLook = clamp(12.0 + forward * 0.86, 20.0, 50.0);
            for (double ahead = 4.0; ahead <= maxLook; ahead += 5.0) {
                double k = 0.25 * (sample(centerK, s + ahead - 4.0)
                        + 2.0 * sample(centerK, s + ahead)
                        + sample(centerK, s + ahead + 4.0));
                if (Math.abs(k) > 0.007) {
                    double side = Math.signum(k);
                    double inside = Math.max(0.0, Math.min(0.66 * halfWidth, halfWidth - 2.05));
                    double futureOffset = sample(line.offset,
                            at + Math.min(ahead, 0.40 * forward));
                    double baseInside = Math.max(side * baseOffset, side * futureOffset);
                    double strength = clamp((Math.abs(k) - 0.006) / 0.009, 0.0, 1.0);
                    desired = side * strength * clamp(inside - baseInside, 0.0, MAX_COVER);
                    if (side * cover < -0.20) {
                        desired = 0.0;
                    }
                    break;
                }
            }
        }

        double coverLimit = Math.max(0.0, halfWidth - 1.65);
        desired = clamp(desired, -coverLimit - baseOffset, coverLimit - baseOffset);
        double change = clamp(2.5 * (desired - cover), -1.15, 1.15);
        if (room > 1.15 && predictedRoom > 0.85 && obs.onRoad() && change != 0.0) {
            for (int i = 0; i < count; i++) {
                double x = obs.otherX(i);
                double y = obs.otherY(i);
                double vx = obs.otherVx(i);
                double t = Math.abs(vx) > 0.01 ? clamp(-x / vx, 0.0, 0.60) : 0.0;
                double futureY = y + t * obs.otherVy(i);
                boolean alongside = Math.abs(x) < 4.4 && Math.abs(y) < 4.8
                        && change * y > 0.0;
                boolean converging = Math.abs(x + t * vx) < 4.4 && Math.abs(futureY) < 4.8
                        && change * futureY > 0.0;
                if (alongside || converging) {
                    change = 0.0;
                    break;
                }
            }
        }
        cover = clamp(cover + DT * change, -MAX_COVER, MAX_COVER);
    }

    private double sample(double[] values, double s) {
        double index = wrapS(s) / ds;
        int i = Math.min(n - 1, (int) index);
        int next = i + 1 == n ? 0 : i + 1;
        double t = clamp(index - i, 0.0, 1.0);
        return values[i] + t * (values[next] - values[i]);
    }

    private double sampleHeading(double s) {
        double index = wrapS(s) / ds;
        int i = Math.min(n - 1, (int) index);
        int next = i + 1 == n ? 0 : i + 1;
        double t = clamp(index - i, 0.0, 1.0);
        return line.heading[i] + t * angle(line.heading[next] - line.heading[i]);
    }

    private double wrapS(double s) {
        double wrapped = s % length;
        return wrapped < 0.0 ? wrapped + length : wrapped;
    }

    private static int wrapIndex(int i, int count) {
        if (i >= 0 && i < count) {
            return i;
        }
        int wrapped = i % count;
        return wrapped < 0 ? wrapped + count : wrapped;
    }

    private static double angle(double a) {
        if (a > Math.PI || a < -Math.PI) {
            a %= 2.0 * Math.PI;
            if (a > Math.PI) {
                a -= 2.0 * Math.PI;
            } else if (a < -Math.PI) {
                a += 2.0 * Math.PI;
            }
        }
        return a;
    }

    private static double clamp(double value, double lo, double hi) {
        if (Double.isNaN(value)) {
            value = 0.0;
        }
        return Math.max(lo, Math.min(value, hi));
    }
}
