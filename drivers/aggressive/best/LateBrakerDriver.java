import botracing.api.*;

public class LateBrakerDriver implements Driver {
    private static final double DRAG = 0.0071;
    private static final double PLAN_BRAKE = 29.3;
    private static final double TOP2 = 57.0 * 57.0;

    private int n;
    private double length, step, halfWidth;
    private double[] x, y, heading, curvature, segment, offset, speed2, finish2;
    private double laneShift;
    private int passSide;
    private boolean wasBoosting;

    @Override
    public void init(TrackInfo map) {
        length = map.length();
        halfWidth = 0.5 * map.roadWidth();
        n = Math.max(16, (int) Math.ceil(length / 3.0));
        step = length / n;
        laneShift = 0.0;
        passSide = 0;
        wasBoosting = false;

        double[] cx = new double[n], cy = new double[n];
        double[] nx = new double[n], ny = new double[n], centerK = new double[n];
        int samples = map.sampleCount();

        for (int i = 0; i < n; i++) {
            double p = (double) i * samples / n;
            int a = (int) p, b = (a + 1) % samples;
            cx[i] = mix(map.x(a), map.x(b), p - a);
            cy[i] = mix(map.y(a), map.y(b), p - a);
        }

        double maxK2 = 0.0;
        for (int i = 0; i < n; i++) {
            int a = wrap(i - 1), b = wrap(i + 1);
            double dx0 = cx[i] - cx[a], dy0 = cy[i] - cy[a];
            double dx1 = cx[b] - cx[i], dy1 = cy[b] - cy[i];
            double h = Math.atan2(cy[b] - cy[a], cx[b] - cx[a]);
            nx[i] = -Math.sin(h);
            ny[i] = Math.cos(h);
            double ds = 0.5 * (Math.hypot(dx0, dy0) + Math.hypot(dx1, dy1));
            centerK[i] = clamp(Math.atan2(dx0 * dy1 - dy0 * dx1,
                                          dx0 * dx1 + dy0 * dy1)
                              / Math.max(0.1, ds), -0.25, 0.25);
            maxK2 = Math.max(maxK2, centerK[i] * centerK[i]);
        }

        double room = clamp(halfWidth - 1.65, 0.0, halfWidth * 0.78);
        double[][] work = new double[10][n + 1];
        double[] line = null;
        double bestScore = Double.POSITIVE_INFINITY;

        for (int trial = 0; trial < 4; trial++) {
            double emphasis = trial == 0 ? 0.0 : (trial == 2 ? 0.8 : 0.45);
            double distanceBias = trial == 2 ? 0.00013 : (trial == 3 ? 0.00026 : 0.0);
            double[] d = optimize(centerK, maxK2, room, emphasis, distanceBias,
                                  trial == 0 ? 320 : 540);
            double score = evaluate(cx, cy, nx, ny, d, work);
            if (line == null || score < bestScore - 0.020) {
                line = d;
                bestScore = score;
            }
        }

        // Refine whole entries and exits, not isolated apex points. The
        // forward/backward speed model also prices the next corner in an esses.
        double[] seed = line.clone();
        double[] trial = new double[n];
        double[] shape = new double[29];
        for (int pass = 0; pass < 3 && room > 0.1; pass++) {
            int span = pass == 0 ? 14 : (pass == 1 ? 10 : 7);
            int stride = pass == 0 ? 9 : (pass == 1 ? 7 : 6);
            double amplitude = pass == 0 ? 0.88 : (pass == 1 ? 0.62 : 0.40);
            for (int j = -span; j <= span; j++) {
                double z = (double) j / span;
                double w = 1.0 - z * z;
                shape[j + span] = w * w * w;
            }
            for (int c = pass * 3; c < n; c += stride) {
                double chosen = 0.0;
                double winner = bestScore;
                for (int side = -1; side <= 1; side += 2) {
                    double size = amplitude;
                    for (int j = 1 - span; j < span; j++) {
                        int i = wrap(c + j);
                        double bound = side > 0
                                ? Math.min(room, seed[i] + 1.65) - line[i]
                                : line[i] - Math.max(-room, seed[i] - 1.65);
                        size = Math.min(size, bound / shape[j + span]);
                    }
                    if (size < 0.09) {
                        continue;
                    }
                    double delta = side * size;
                    for (int i = 0; i < n; i++) {
                        trial[i] = line[i];
                    }
                    for (int j = 1 - span; j < span; j++) {
                        trial[wrap(c + j)] += delta * shape[j + span];
                    }
                    double score = evaluate(cx, cy, nx, ny, trial, work);
                    if (score < winner - 0.0020) {
                        winner = score;
                        chosen = delta;
                    }
                }
                if (chosen != 0.0) {
                    for (int j = 1 - span; j < span; j++) {
                        line[wrap(c + j)] += chosen * shape[j + span];
                    }
                    bestScore = winner;
                }
            }
        }

        evaluate(cx, cy, nx, ny, line, work);
        x = work[0];
        y = work[1];
        heading = work[2];
        segment = work[3];
        curvature = work[5];
        speed2 = work[6];
        finish2 = work[7];
        offset = line;
    }

    private double evaluate(double[] cx, double[] cy, double[] nx, double[] ny,
                            double[] d, double[][] w) {
        double[] px = w[0], py = w[1], h = w[2], ds = w[3];
        double[] rawK = w[4], smoothK = w[5], repeat = w[6], finish = w[7];
        double[] accel = w[8], brake = w[9];

        for (int i = 0; i < n; i++) {
            px[i] = cx[i] + nx[i] * d[i];
            py[i] = cy[i] + ny[i] * d[i];
        }
        for (int i = 0; i < n; i++) {
            int a = wrap(i - 1), b = wrap(i + 1);
            h[i] = Math.atan2(py[b] - py[a], px[b] - px[a]);
            double dx = px[b] - px[i], dy = py[b] - py[i];
            ds[i] = Math.max(0.2, Math.sqrt(dx * dx + dy * dy));
            brake[i] = Math.expm1(2.0 * DRAG * ds[i]);
            accel[i] = brake[i] / (1.0 + brake[i]);
        }
        for (int i = 0; i < n; i++) {
            int a = wrap(i - 1), b = wrap(i + 1);
            double dh = h[b] - h[a];
            if (dh > Math.PI) {
                dh -= 2.0 * Math.PI;
            } else if (dh < -Math.PI) {
                dh += 2.0 * Math.PI;
            }
            rawK[i] = dh / (ds[a] + ds[i]);
        }

        double roughness = 0.0;
        for (int i = 0; i < n; i++) {
            int a = wrap(i - 1), b = wrap(i + 1);
            smoothK[i] = (rawK[a] + 2.0 * rawK[i] + rawK[b]) * 0.25;
            double demand = Math.max(Math.abs(smoothK[i]), 0.95 * Math.abs(rawK[i]));
            demand = Math.max(demand, 0.85 * Math.max(Math.abs(rawK[a]),
                                                      Math.abs(rawK[b])));
            // Use more of the available grip in settled bends; leave steering
            // headroom where the line is tightening or changing direction.
            double variation = Math.max(Math.abs(rawK[i] - rawK[a]),
                                        Math.abs(rawK[b] - rawK[i]));
            double settled = 1.0 - clamp(variation / (0.003 + 0.27 * demand), 0.0, 1.0);
            double edgeRoom = clamp((halfWidth - Math.abs(d[i]) - 1.55) / 1.1,
                                    0.0, 1.0);
            double grip = 21.35 + 0.90 * settled * edgeRoom;
            repeat[i] = Math.min(TOP2, grip / Math.max(0.0001, demand));
            finish[i] = repeat[i];

            double bendInOffset = d[a] - 2.0 * d[i] + d[b];
            roughness += bendInOffset * bendInOffset;
        }

        // The finish profile still respects the corner at the stripe, but
        // doesn't reserve braking distance for a corner beyond it.
        finish[n] = finish[0];
        double brakeTerm = (PLAN_BRAKE + 0.4) / DRAG;
        for (int i = n - 1; i >= 0; i--) {
            double exit = finish[i + 1];
            finish[i] = Math.min(finish[i], exit + (exit + brakeTerm) * brake[i]);
        }
        for (int j = 2 * n - 1; j >= 0; j--) {
            int i = j % n;
            double exit = repeat[wrap(i + 1)];
            repeat[i] = Math.min(repeat[i], exit + (exit + brakeTerm) * brake[i]);
        }

        double time = 0.0;
        double v2 = Math.min(262.0, finish[0]);
        double v = Math.sqrt(v2);
        for (int i = 0; i < n; i++) {
            double engine = i * step < 47.0 ? 23.4 : 15.8;
            double exit = v2 + ((engine - 0.4) / DRAG - v2) * accel[i];
            exit = Math.min(exit, finish[i + 1]);
            double exitV = Math.sqrt(exit);
            time += 2.0 * ds[i] / Math.max(1.0, v + exitV);
            v2 = exit;
            v = exitV;
        }
        return time + 0.012 * roughness + 0.009 * d[0] * d[0]
                    + 0.004 * d[n - 2] * d[n - 2];
    }

    private double[] optimize(double[] k, double maxK2, double room,
                              double emphasis, double distanceBias, int iterations) {
        double[] d = new double[n], z = new double[n];
        double[] residual = new double[n], weight = new double[n];
        double invDs2 = 1.0 / (step * step);
        double pull = 0.0000025;
        double bound = 4.0 * invDs2 + maxK2;
        double rate = 1.0 / ((1.0 + emphasis) * bound * bound + pull);

        for (int i = 0; i < n; i++) {
            double localK = (Math.abs(k[wrap(i - 1)]) + 2.0 * Math.abs(k[i])
                           + Math.abs(k[wrap(i + 1)])) * 0.25;
            weight[i] = 1.0 + emphasis * clamp(localK / 0.045, 0.0, 1.0);
        }

        for (int iter = 0; iter < iterations; iter++) {
            double momentum = Math.min(0.96, iter / (iter + 3.0));
            for (int i = 0; i < n; i++) {
                int a = i == 0 ? n - 1 : i - 1;
                int b = i + 1 == n ? 0 : i + 1;
                residual[i] = weight[i] * (k[i] + k[i] * k[i] * z[i]
                                + invDs2 * (z[a] - 2.0 * z[i] + z[b]));
            }
            for (int i = 0; i < n; i++) {
                int a = i == 0 ? n - 1 : i - 1;
                int b = i + 1 == n ? 0 : i + 1;
                double gradient = k[i] * k[i] * residual[i] + pull * z[i]
                        + invDs2 * (residual[a] - 2.0 * residual[i] + residual[b])
                        - distanceBias * k[i];
                double next = clamp(z[i] - rate * gradient, -room, room);
                z[i] = next + momentum * (next - d[i]);
                d[i] = next;
            }
        }

        for (int i = 0; i < n; i++) {
            residual[i] = (d[wrap(i - 2)] + 4.0 * d[wrap(i - 1)] + 6.0 * d[i]
                           + 4.0 * d[wrap(i + 1)] + d[wrap(i + 2)]) / 16.0;
        }
        return residual;
    }

    @Override
    public Controls decide(Observation obs) {
        if (!obs.started()) {
            return new Controls(0.0, 0.0, 0.0, 0.0);
        }

        double u = Math.max(0.0, obs.forwardSpeed());
        double speed = obs.speed();
        double s = obs.trackS();
        int seed = wrap((int) Math.floor(s / step));
        int best = seed;
        double bestF = 0.0, bestDist = Double.POSITIVE_INFINITY;
        double px = obs.x(), py = obs.y();

        for (int j = -3; j <= 3; j++) {
            int a = wrap(seed + j), b = wrap(a + 1);
            double dx = x[b] - x[a], dy = y[b] - y[a];
            double f = clamp(((px - x[a]) * dx + (py - y[a]) * dy)
                             / Math.max(0.04, dx * dx + dy * dy), 0.0, 1.0);
            double ex = px - (x[a] + f * dx), ey = py - (y[a] + f * dy);
            double dist = ex * ex + ey * ey;
            if (dist < bestDist) {
                bestDist = dist;
                best = a;
                bestF = f;
            }
        }

        int next = wrap(best + 1);
        double lineH = heading[best] + bestF * angle(heading[next] - heading[best]);
        double dx = px - mix(x[best], x[next], bestF);
        double dy = py - mix(y[best], y[next], bestF);
        double cross = -Math.sin(lineH) * dx + Math.cos(lineH) * dy;
        double p = best + bestF;
        double gridRate = u / segment[best];
        double kNow = sample(curvature, p);
        double kLead = 0.25 * sample(curvature, p + gridRate * 0.08)
                     + 0.75 * sample(curvature, p + gridRate * 0.17);

        boolean finishing = obs.lap() == obs.totalLaps() - 1
                && obs.tick() > 360 && s > 0.5 * length;
        double planP = finishing && p < 0.25 * n ? p + n : p;
        double q = planP + gridRate * 0.035;
        double plan = Math.sqrt(profile(q, finishing));
        double target = plan;

        double edge = obs.trackOffset();
        double lineOffset = mix(offset[best], offset[next], bestF);
        double wantedShift = 0.0;
        double trafficTarget = 60.0;
        double hError = angle(obs.heading() - lineH);
        int lead = -1;
        double nearest = 39.0;

        for (int i = 0; i < obs.otherCount(); i++) {
            double ox = obs.otherX(i);
            if (ox > 2.0 && ox < nearest && obs.otherGap(i) > 0.0
                    && Math.abs(obs.otherY(i)) < 4.6
                    && (obs.otherVx(i) < -0.4 || ox < 11.0)) {
                nearest = ox;
                lead = i;
            }
        }

        double passingEdge = Math.max(0.0, halfWidth - 1.45);
        if (lead >= 0 && obs.onRoad()) {
            double otherY = obs.otherY(lead);
            double bend = sample(curvature, p + gridRate * 0.55);
            int inside = Math.abs(bend) > 0.0025 ? (bend > 0.0 ? 1 : -1)
                                                : (otherY > 0.0 ? -1 : 1);
            double rivalOffset = cross + otherY * Math.cos(hError)
                                       + nearest * Math.sin(hError);
            if (passSide == 0) {
                double insideOffset = lineOffset + rivalOffset + inside * 3.2;
                passSide = Math.abs(insideOffset) <= passingEdge ? inside : -inside;
            }
            wantedShift = clamp(rivalOffset + passSide * 3.2,
                                -passingEdge - lineOffset, passingEdge - lineOffset);
            wantedShift = clamp(wantedShift, -5.0, 5.0);
        } else {
            boolean alongside = false;
            for (int i = 0; i < obs.otherCount(); i++) {
                if (obs.otherX(i) > -5.0 && obs.otherX(i) < 4.0
                        && Math.abs(obs.otherY(i)) < 4.0) {
                    alongside = true;
                }
            }
            if (alongside && obs.onRoad()) {
                wantedShift = laneShift;
            } else {
                passSide = 0;
            }
        }

        laneShift += clamp(wantedShift - laneShift, -0.065, 0.065);
        laneShift = clamp(laneShift, -passingEdge - lineOffset, passingEdge - lineOffset);

        for (int i = 0; i < obs.otherCount(); i++) {
            double ox = obs.otherX(i), oy = obs.otherY(i);
            if (ox <= 0.0 || ox > 32.0 || Math.abs(oy) > 5.5) {
                continue;
            }
            double closing = Math.max(0.0, -obs.otherVx(i));
            double t = clamp((ox - 3.0) / Math.max(2.0, closing), 0.0, 0.65);
            double shiftMotion = clamp(wantedShift - laneShift, -3.5 * t, 3.5 * t);
            double futureY = oy + obs.otherVy(i) * t - shiftMotion;
            if (Math.abs(futureY) < 2.95 || (ox < 5.5 && Math.abs(oy) < 2.8)) {
                double gap = Math.max(0.0, ox - 4.1);
                double allowance = Math.min(1.65 * gap, Math.sqrt(29.0 * gap));
                trafficTarget = Math.min(trafficTarget,
                        Math.max(0.0, u + obs.otherVx(i) + allowance));
            }
        }
        target = Math.min(target, trafficTarget);

        double slip = Math.atan2(obs.lateralSpeed(), Math.max(4.0, u));
        double trackingError = cross - laneShift;
        double correction = Math.atan2(trackingError, 4.8 + 0.34 * u);
        double yaw = u * kLead - 3.6 * (hError + correction + 0.64 * slip);

        double trackError = angle(obs.headingError());
        double outwardSpeed = u * Math.sin(trackError)
                            + obs.lateralSpeed() * Math.cos(trackError);
        if (edge < 0.0) {
            outwardSpeed = -outwardSpeed;
        }
        double edgeRisk = Math.abs(edge) + 0.28 * Math.max(0.0, outwardSpeed) - halfWidth;
        if (edgeRisk > -0.55) {
            double recovery = clamp((edgeRisk + 0.55) / 1.65, 0.0, 1.0);
            double centerCorrection = Math.atan2(edge, 7.0 + 0.43 * u);
            double centerYaw = u * obs.aheadCurvature(0)
                    - 3.6 * (trackError + centerCorrection + 0.6 * slip);
            yaw = mix(yaw, centerYaw, recovery);
            if (outwardSpeed > 1.0 || !obs.onRoad()) {
                target = Math.min(target, mix(38.0, 19.0, recovery));
            }
        }

        if (!obs.onRoad() || Math.abs(trackError) > 0.85) {
            int aim = u < 15.0 ? 1 : 3;
            double bearing = Math.atan2(obs.aheadY(aim), obs.aheadX(aim));
            double recovery = !obs.onRoad() ? 0.75
                    : clamp((Math.abs(trackError) - 0.85) * 1.5, 0.0, 1.0);
            yaw = mix(yaw, 3.1 * bearing - 1.1 * slip, recovery);
            target = Math.min(target, Math.abs(trackError) > 1.0 ? 10.0 : 19.0);
        }
        if (Math.abs(slip) > 0.095) {
            target = Math.min(target, Math.max(12.0, u - 21.0 * (Math.abs(slip) - 0.095)));
        }

        double grip = obs.onRoad() ? 23.0 : 10.35;
        double yawMax = Math.min(Math.min(Math.max(u, 0.5) / 5.5, 2.6),
                                 1.12 * grip / Math.max(u, 1.0));
        double steer = (yaw + 0.11 * (yaw - obs.yawRate())) / yawMax;

        double drag = 0.4 + DRAG * speed * speed + (obs.onRoad() ? 0.0 : 0.55 * u);
        double effort = drag + 9.5 * (target - u);
        if (obs.onRoad() && target >= plan - 0.05 && u > 5.0) {
            double dq = Math.max(0.25, 0.055 * gridRate);
            double q0 = q - dq, q1 = q + dq;
            if (finishing) {
                q0 = Math.min(n, q0);
                q1 = Math.min(n, q1);
            }
            double slope = (profile(q1, finishing) - profile(q0, finishing))
                         / (2.0 * Math.max(0.1, q1 - q0) * segment[best]);
            double ff = clamp(slope * u / Math.max(5.0, plan), -30.0 - drag, 9.0);

            if (ff < 0.0) {
                // Stay on power below the envelope, then use its full
                // deceleration as soon as the car reaches the braking ramp.
                double band = mix(3.5, 2.65, clamp((-ff - 15.0) / 22.0, 0.0, 1.0));
                ff *= clamp(1.0 - (plan - u - 0.30) / band, 0.0, 1.0);
            }
            effort += ff;
        }

        double throttle = clamp(effort / 15.0, 0.0, 1.0);
        double brake = u > 0.9 ? clamp(-effort / 30.0, 0.0, 1.0) : 0.0;
        double boost = 0.0;
        double energy = obs.boostEnergy();

        if (throttle > 0.99 && obs.onRoad() && energy > (wasBoosting ? 0.008 : 0.019)
                && edgeRisk < -0.60 && Math.abs(trackingError) < 1.15
                && Math.abs(hError) < 0.115 && Math.abs(slip) < 0.055) {
            double nearD = Math.max(8.0, u * 0.36);
            double farD = Math.max(15.0, u * 0.68);
            double remaining = length - s;
            if (finishing) {
                nearD = Math.min(nearD, remaining);
                farD = Math.min(farD, remaining);
            }
            double look = planP + nearD / segment[best];
            double far = planP + farD / segment[best];
            double futureLimit = Math.min(trafficTarget, Math.sqrt(profile(look, finishing)));
            double farLimit = Math.min(trafficTarget, Math.sqrt(profile(far, finishing)));
            double horizon = Math.min(0.36, nearD / Math.max(10.0, u));
            double projected = Math.min(57.0, u + horizon * Math.max(0.0, 24.0 - drag));
            double aheadK = Math.max(Math.abs(kNow), Math.abs(kLead));
            aheadK = Math.max(aheadK, Math.abs(sample(curvature, look)));
            aheadK = Math.max(aheadK, Math.abs(sample(curvature, 0.5 * (planP + look))));
            double lateral = aheadK * Math.max(projected * projected, 225.0);

            boolean spendToFinish = finishing
                    && remaining < Math.max(55.0, u * (1.25 + energy / 0.45));
            boolean worthSpending = u < 43.5 || energy > 0.15 || spendToFinish
                    || (farLimit > u + 3.0 && energy > 0.055);
            double headroom = futureLimit - projected;
            double exitRoom = farLimit - u;
            if (worthSpending && headroom > 0.15 && exitRoom > 0.30) {
                double lateralCeiling = spendToFinish ? 12.0 : 10.6;
                double straightAllowance = clamp((lateralCeiling - lateral) / 3.2, 0.0, 1.0);
                double speedAllowance = Math.min(clamp((headroom - 0.15) / 0.95, 0.0, 1.0),
                                                 clamp((exitRoom - 0.30) / 0.9, 0.0, 1.0));
                boost = straightAllowance * speedAllowance
                        * clamp((effort - 15.0) / 9.0, 0.0, 1.0);
            }
        }
        wasBoosting = boost > 0.0;

        return new Controls(clamp(throttle, 0.0, 1.0), clamp(brake, 0.0, 1.0),
                            clamp(steer, -1.0, 1.0), clamp(boost, 0.0, 1.0));
    }

    private double profile(double p, boolean finishing) {
        if (!finishing) {
            return sample(speed2, p);
        }
        if (p >= n) {
            return finish2[n];
        }
        int i = Math.max(0, (int) Math.floor(p));
        return mix(finish2[i], finish2[i + 1], clamp(p - i, 0.0, 1.0));
    }

    private int wrap(int i) {
        int r = i % n;
        return r < 0 ? r + n : r;
    }

    private double sample(double[] a, double p) {
        int i = (int) Math.floor(p);
        return mix(a[wrap(i)], a[wrap(i + 1)], p - i);
    }

    private static double angle(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    private static double mix(double a, double b, double f) {
        return a + (b - a) * f;
    }

    private static double clamp(double v, double lo, double hi) {
        if (Double.isNaN(v)) {
            return lo <= 0.0 && hi >= 0.0 ? 0.0 : lo;
        }
        return Math.max(lo, Math.min(hi, v));
    }
}
