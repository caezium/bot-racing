import botracing.api.*;

public class SmoothLineDriver implements Driver {
    private static final double DRAG = 0.0071;
    private static final double ROLLING = 0.4;
    private static final double GRIP = 23.0;
    private static final double CORNER_LOAD = 21.7;
    private static final double BRAKING = 21.0;
    private static final double STRAIGHT_BRAKING = 25.5;
    private static final double PLAN_POWER = 16.5;
    private static final double MAX_SPEED_SQ = 55.0 * 55.0;

    private int count;
    private double step, halfWidth;
    private double[] centerX, centerY, lineX, lineY;
    private double[] edge, curvature, speedSquared;

    @Override
    public void init(TrackInfo map) {
        halfWidth = 0.5 * map.roadWidth();
        count = Math.max(12, (int) Math.ceil(map.length() / 2.7));
        step = map.length() / count;

        centerX = new double[count];
        centerY = new double[count];
        lineX = new double[count];
        lineY = new double[count];
        edge = new double[count];
        curvature = new double[count];
        speedSquared = new double[count];

        double[] mx = map.xs(), my = map.ys();
        double[] nx = new double[count], ny = new double[count];
        for (int i = 0; i < count; i++) {
            double q = (double) i * mx.length / count;
            int p = (int) q, n = (p + 1) % mx.length;
            centerX[i] = mix(mx[p], mx[n], q - p);
            centerY[i] = mix(my[p], my[n], q - p);
        }

        for (int i = 0; i < count; i++) {
            int p = wrap(i - 1), n = wrap(i + 1);
            double dx = centerX[n] - centerX[p], dy = centerY[n] - centerY[p];
            double norm = Math.max(0.01, Math.hypot(dx, dy));
            nx[i] = -dy / norm;
            ny[i] = dx / norm;
            curvature[i] = bend(centerX, centerY, i);
        }

        double room = Math.max(0.0, Math.min(0.77 * halfWidth, halfWidth - 1.95));
        new LinePlanner(nx, ny, makeSeed(room), room).run();

        for (int i = 0; i < count; i++) {
            int n = wrap(i + 1);
            edge[i] = Math.max(0.10, Math.hypot(lineX[n] - lineX[i], lineY[n] - lineY[i]));
            curvature[i] = bend(lineX, lineY, i);
        }
        for (int i = 0; i < count; i++) {
            double limit = curvatureLimit(Math.abs(curvature[wrap(i - 1)]),
                    Math.abs(curvature[i]), Math.abs(curvature[wrap(i + 1)]));
            speedSquared[i] = Math.min(MAX_SPEED_SQ, CORNER_LOAD / Math.max(0.0001, limit));
        }

        for (int j = 2 * count - 1; j >= 0; j--) {
            int i = j % count, n = wrap(i + 1);
            // Keep the proven braking margin through turn-in. Use more of
            // the available brake only where the line is still lightly loaded.
            double peakK = Math.max(Math.abs(curvature[wrap(i - 1)]),
                    Math.max(Math.abs(curvature[i]), Math.abs(curvature[n])));
            peakK = Math.max(peakK, 0.85 * Math.abs(curvature[wrap(i + 2)]));
            double nextSq = speedSquared[n];
            double trialSq = Math.min(speedSquared[i],
                    nextSq + 2.0 * STRAIGHT_BRAKING * edge[i]);
            double load = peakK * trialSq;
            double braking = mix(BRAKING, STRAIGHT_BRAKING,
                    1.0 - smoothStep((load - 4.0) / 12.0));
            speedSquared[i] = Math.min(speedSquared[i], nextSq + 2.0 * braking * edge[i]);
        }
    }

    private static double curvatureLimit(double prev, double k, double next) {
        return Math.max(0.955 * k, 0.50 * k + 0.25 * (prev + next));
    }

    private double[] makeSeed(double room) {
        double[] base = new double[count], diagonal = new double[count];
        double[] weight = new double[count], residual = new double[count];
        double[] offset = new double[count], search = new double[count];
        double h2 = step * step, maxWeight = 1.0;
        for (int i = 0; i < count; i++) {
            double k = 0.50 * curvature[i]
                    + 0.25 * (curvature[wrap(i - 1)] + curvature[wrap(i + 1)]);
            base[i] = h2 * k;
            diagonal[i] = -2.0 + Math.min(0.45, h2 * k * k);
            weight[i] = 1.0 + Math.min(0.85, 11.0 * Math.abs(k));
            maxWeight = Math.max(maxWeight, weight[i]);
        }

        double gain = 0.054 / maxWeight;
        for (int pass = 0; pass < 220; pass++) {
            for (int i = 0; i < count; i++) {
                residual[i] = weight[i] * (base[i] + diagonal[i] * search[i]
                        + search[wrap(i - 1)] + search[wrap(i + 1)]);
            }
            double momentum = Math.min(0.955, pass / (pass + 3.0));
            for (int i = 0; i < count; i++) {
                double gradient = diagonal[i] * residual[i]
                        + residual[wrap(i - 1)] + residual[wrap(i + 1)]
                        + 0.0006 * search[i];
                double next = clamp(search[i] - gain * gradient, -room, room);
                search[i] = clamp(next + momentum * (next - offset[i]), -room, room);
                offset[i] = next;
            }
        }
        return offset;
    }

    private final class LinePlanner {
        private final double[] nx, ny, seed;
        private final double room;
        private final int[] prev = new int[count], next = new int[count];
        private final double[] x = new double[count], y = new double[count];
        private final double[] dx = new double[count], dy = new double[count];
        private final double[] len = new double[count], angle = new double[count];
        private final double[] offset = new double[count], reference = new double[count];
        private final double[] k = new double[count], absK = new double[count];
        private final double[] cap = new double[count], w = new double[count];
        private final double[] speed = new double[count], decay = new double[count];
        private final byte[] limiter = new byte[count];
        private final boolean[] braked = new boolean[2 * count];
        private final boolean[] accelerated = new boolean[2 * count];
        private final double[] accelEdgeGrad = new double[2 * count];
        private final double[] gW = new double[count], gLen = new double[count];
        private final double[] gAbs = new double[count], gK = new double[count];
        private final double[] gAngle = new double[count], gOffset = new double[count];
        private final double[] gradient = new double[count];
        private final double[] direction = new double[count], scratch = new double[count];

        LinePlanner(double[] nx, double[] ny, double[] seed, double room) {
            this.nx = nx;
            this.ny = ny;
            this.seed = seed;
            this.room = room;
            for (int i = 0; i < count; i++) {
                prev[i] = wrap(i - 1);
                next[i] = wrap(i + 1);
                reference[i] = smooth(seed, i);
            }
        }

        void run() {
            double[] best = seed.clone(), trial = new double[count];
            for (int stage = 0; stage < 4 && room > 0.0; stage++) {
                int smoothing = stage == 0 ? 16 : stage == 1 ? 8 : stage == 2 ? 4 : 2;
                double stride = stage == 3 ? 0.24 : 0.58;
                for (int pass = 0; pass < 44; pass++) {
                    double value = evaluate(best, true);
                    for (int i = 0; i < count; i++) {
                        double g = gradient[i];
                        if ((best[i] <= -room && g > 0.0)
                                || (best[i] >= room && g < 0.0)) g = 0.0;
                        direction[i] = g;
                    }
                    for (int s = 0; s < smoothing; s++) {
                        for (int i = 0; i < count; i++) {
                            scratch[i] = 0.50 * direction[i]
                                    + 0.25 * (direction[prev[i]] + direction[next[i]]);
                        }
                        for (int i = 0; i < count; i++) direction[i] = scratch[i];
                    }

                    double peak = 0.0;
                    for (int i = 0; i < count; i++) peak = Math.max(peak, Math.abs(direction[i]));
                    if (peak < 1e-8) break;

                    boolean improved = false;
                    for (int attempt = 0; attempt < 8; attempt++) {
                        double scale = stride / peak;
                        for (int i = 0; i < count; i++) {
                            trial[i] = clamp(best[i] - scale * direction[i], -room, room);
                        }
                        if (evaluate(trial, false) < value - 0.000004) {
                            double[] swap = best;
                            best = trial;
                            trial = swap;
                            stride = Math.min(0.78, stride * 1.22);
                            improved = true;
                            break;
                        }
                        stride *= 0.5;
                    }
                    if (!improved || stride < 0.001) break;
                }
            }
            evaluate(best, false);
            for (int i = 0; i < count; i++) {
                lineX[i] = x[i];
                lineY[i] = y[i];
            }
        }

        private double smooth(double[] d, int i) {
            return (d[wrap(i - 2)] + 4.0 * d[prev[i]] + 6.0 * d[i]
                    + 4.0 * d[next[i]] + d[wrap(i + 2)]) * 0.0625;
        }

        private double evaluate(double[] d, boolean differentiate) {
            double equilibrium = PLAN_POWER / DRAG;
            for (int i = 0; i < count; i++) {
                offset[i] = smooth(d, i);
                x[i] = centerX[i] + nx[i] * offset[i];
                y[i] = centerY[i] + ny[i] * offset[i];
            }
            for (int i = 0; i < count; i++) {
                dx[i] = x[next[i]] - x[i];
                dy[i] = y[next[i]] - y[i];
                len[i] = Math.max(0.10, Math.sqrt(dx[i] * dx[i] + dy[i] * dy[i]));
                angle[i] = Math.atan2(dy[i], dx[i]);
                decay[i] = Math.exp(-2.0 * DRAG * len[i]);
            }
            for (int i = 0; i < count; i++) {
                int p = prev[i];
                double turn = angle[i] - angle[p];
                if (turn > Math.PI) turn -= 2.0 * Math.PI;
                if (turn < -Math.PI) turn += 2.0 * Math.PI;
                k[i] = 2.0 * turn / (len[p] + len[i]);
                absK[i] = Math.sqrt(k[i] * k[i] + 0.0006 * 0.0006);
            }
            for (int i = 0; i < count; i++) {
                double local = 0.955 * absK[i];
                double blend = 0.50 * absK[i] + 0.25 * (absK[prev[i]] + absK[next[i]]);
                cap[i] = Math.max(local, blend);
                w[i] = Math.min(MAX_SPEED_SQ, CORNER_LOAD / cap[i]);
                limiter[i] = w[i] == MAX_SPEED_SQ ? (byte) 0 : local >= blend ? (byte) 1 : (byte) 2;
            }

            for (int j = 2 * count - 1; j >= 0; j--) {
                int i = j % count;
                double bound = w[next[i]] + 2.0 * BRAKING * len[i];
                braked[j] = bound < w[i];
                if (braked[j]) w[i] = bound;
            }
            for (int j = 0; j < 2 * count; j++) {
                int i = j % count, n = next[i];
                double bound = equilibrium + (w[i] - equilibrium) * decay[i];
                accelerated[j] = bound < w[n];
                if (accelerated[j]) {
                    w[n] = bound;
                    accelEdgeGrad[j] = 2.0 * (PLAN_POWER - DRAG * bound);
                }
            }

            for (int i = 0; i < count; i++) {
                speed[i] = Math.sqrt(w[i]);
                if (differentiate) gW[i] = gLen[i] = gAbs[i] = gK[i] = gAngle[i] = 0.0;
            }
            double cost = 0.0;
            for (int i = 0; i < count; i++) {
                int p = prev[i], n = next[i];
                double sum = speed[i] + speed[n];
                double delta = offset[i] - reference[i], dk = k[i] - k[p];
                cost += 2.0 * len[i] / sum + 0.00009 * delta * delta + 2.0 * dk * dk;
                if (differentiate) {
                    gOffset[i] = 0.00018 * delta;
                    gLen[i] = 2.0 / sum;
                    double t = -len[i] / (sum * sum);
                    gW[i] += t / speed[i];
                    gW[n] += t / speed[n];
                    gK[i] += 4.0 * dk;
                    gK[p] -= 4.0 * dk;
                }
            }
            if (!differentiate) return cost;

            for (int j = 2 * count - 1; j >= 0; j--) {
                if (!accelerated[j]) continue;
                int i = j % count, n = next[i];
                double g = gW[n];
                gW[n] = 0.0;
                gW[i] += g * decay[i];
                gLen[i] += g * accelEdgeGrad[j];
            }
            for (int j = 0; j < 2 * count; j++) {
                if (!braked[j]) continue;
                int i = j % count;
                double g = gW[i];
                gW[i] = 0.0;
                gW[next[i]] += g;
                gLen[i] += g * 2.0 * BRAKING;
            }
            for (int i = 0; i < count; i++) {
                if (limiter[i] == 0) continue;
                double g = -CORNER_LOAD * gW[i] / (cap[i] * cap[i]);
                if (limiter[i] == 1) {
                    gAbs[i] += 0.955 * g;
                } else {
                    gAbs[i] += 0.50 * g;
                    gAbs[prev[i]] += 0.25 * g;
                    gAbs[next[i]] += 0.25 * g;
                }
            }
            for (int i = 0; i < count; i++) {
                int p = prev[i];
                double g = 2.0 * (gK[i] + gAbs[i] * k[i] / absK[i]) / (len[p] + len[i]);
                gAngle[i] += g;
                gAngle[p] -= g;
                double gl = -0.5 * g * k[i];
                gLen[i] += gl;
                gLen[p] += gl;
            }
            for (int i = 0; i < count; i++) {
                int n = next[i];
                double along = gLen[i] / len[i];
                double across = gAngle[i] / (len[i] * len[i]);
                double gx = along * dx[i] - across * dy[i];
                double gy = along * dy[i] + across * dx[i];
                gOffset[i] -= gx * nx[i] + gy * ny[i];
                gOffset[n] += gx * nx[n] + gy * ny[n];
            }
            for (int i = 0; i < count; i++) gradient[i] = smooth(gOffset, i);
            return cost;
        }
    }

    @Override
    public Controls decide(Observation obs) {
        if (!obs.started()) return new Controls(0.0, 0.0, 0.0, 0.0);

        boolean onRoad = obs.onRoad();
        double v = Math.max(0.0, obs.forwardSpeed());
        double yaw = obs.yawRate();
        double lead = 0.122, turn = 0.5 * lead * yaw;
        double ct = Math.cos(turn), st = Math.sin(turn);
        double px = obs.x() + lead * (ct * obs.vx() - st * obs.vy());
        double py = obs.y() + lead * (st * obs.vx() + ct * obs.vy());
        double heading = obs.heading() + lead * yaw;
        double q = project(px, py, obs.trackS() / step);

        double lateral = obs.forwardSpeed() * Math.sin(obs.headingError())
                + obs.lateralSpeed() * Math.cos(obs.headingError());
        double offset = obs.trackOffset();
        double edgeRisk = Math.max(Math.abs(offset), Math.abs(offset + 0.33 * lateral));
        double recenter = smoothStep((edgeRisk - halfWidth + 1.45) / 1.8);
        if (!onRoad) recenter = Math.max(recenter, 0.88);

        double look = 5.2 + 0.34 * obs.speed();
        double nearK = at(curvature, advance(q, 0.22 * look));
        double midK = at(curvature, advance(q, 0.53 * look));
        double farK = at(curvature, advance(q, 0.86 * look));
        double bendAhead = look * Math.max(0.8 * Math.abs(nearK), Math.abs(midK));
        double tight = smoothStep((bendAhead - 0.23) / 0.48);
        double transition = smoothStep((look * Math.abs(midK - nearK) - 0.13) / 0.50);
        // Keep the first apex in view when the following turn bends the other way.
        double reversal = smoothStep((-nearK * farK * look * look - 0.025) / 0.12);
        look -= (1.40 + 0.55 * transition) * tight + 0.85 * reversal;

        double target = advance(q, look);
        double tx = mix(splineAt(lineX, target), at(centerX, target), recenter);
        double ty = mix(splineAt(lineY, target), at(centerY, target), recenter);
        double dx = tx - px, dy = ty - py;
        double c = Math.cos(heading), s = Math.sin(heading);
        double front = c * dx + s * dy;
        double right = -s * dx + c * dy;
        double steerK = 2.0 * right / Math.max(5.0, front * front + right * right);

        double grip = onRoad ? GRIP : 0.45 * GRIP;
        double u = Math.max(2.0, Math.abs(obs.forwardSpeed()));
        double authority = Math.min(u / 5.5, Math.min(2.6, 1.12 * grip / u));
        double steer = steerK * u / authority;
        if (front < 0.5) steer = 1.25 * Math.atan2(right, front);

        double station = advance(q, -0.041 * v);
        double back = 1.6 + 0.040 * v;
        double forward = 2.2 + 0.064 * v;
        double nowSq = at(speedSquared, station);
        double prevSq = at(speedSquared, advance(station, -back));
        double nextSq = at(speedSquared, advance(station, forward));
        double targetSpeed = Math.sqrt(nowSq);
        double slopeIn = (nowSq - prevSq) / (2.0 * back);
        double slopeOut = (nextSq - nowSq) / (2.0 * forward);
        double release = smoothStep((-slopeIn - 4.0) / 12.0)
                * smoothStep((slopeOut - slopeIn - 3.0) / 14.0);
        double slope = mix(slopeIn, slopeOut, 0.58 + 0.13 * release);
        if (slope > 0.0) {
            slope = Math.min(slope, Math.max(0.0, Math.min(slopeOut, slopeIn + 4.0)));
            slope *= 1.0 - recenter;
        }
        slope = clamp(slope, -STRAIGHT_BRAKING, 12.0);
        double feed = slope * clamp((v - targetSpeed + 3.8) / 3.8, 0.0, 1.0);

        if (recenter > 0.0) {
            double recover = Math.sqrt(13.5 / Math.max(0.006, Math.abs(steerK)));
            recover = Math.min(recover, onRoad ? 37.0 : 18.0);
            targetSpeed = mix(targetSpeed, Math.min(targetSpeed, Math.max(9.0, recover)), recenter);
        }

        double demand = clamp(4.9 * (targetSpeed - v) + feed, -34.0, 27.0);
        double drag = DRAG * v * v + ROLLING;
        if (!onRoad) drag += 0.55 * v;
        double power = demand + drag;
        double throttle = clamp(power / 15.0, 0.0, 1.0);
        double brake = clamp(-power / 30.0, 0.0, 1.0);
        double boost = 0.0;

        double energy = obs.boostEnergy();
        if (power > 15.0 && onRoad && recenter < 0.05 && energy > 0.012 && front > 0.0) {
            double load = Math.max(v * v * Math.abs(steerK), v * Math.abs(yaw));
            double shortRoom = boostRoom(station, v, 0.34);
            double longRoom = boostRoom(station, v, 0.78);
            double exit = smoothStep((slopeOut - 1.5) / 6.0);
            double reserve = smoothStep((energy - 0.09) / 0.34);
            double launch = 1.0 - smoothStep((v - 28.0) / 10.0);
            double window = smoothStep((longRoom - (2.0 - 1.1 * reserve - 0.7 * launch)) / 2.7);
            double headroom = smoothStep((shortRoom - 0.40) / 1.9);
            double gripReserve = smoothStep((18.3 + 1.9 * exit - load) / 4.0);
            double normal = window * headroom * gripReserve;

            // Favor slower exits, but only if the middle and end of the
            // boost window both have room. Don't boost into the next apex.
            double exitAssist = 0.74 * exit * launch
                    * smoothStep((energy - 0.08) / 0.24)
                    * smoothStep((shortRoom - 0.65) / 1.8)
                    * smoothStep((Math.min(boostRoom(station, v, 0.54), longRoom) - 1.8) / 2.8)
                    * smoothStep((20.5 - load) / 4.0)
                    * (1.0 - reversal);

            boost = clamp((power - 15.0) / 9.0, 0.0, 1.0) * Math.max(normal, exitAssist);
            if (boost < 0.14) boost = 0.0;
        }

        if (v < 5.0) {
            brake = 0.0;
            throttle = Math.max(0.60, throttle);
        }

        return new Controls(clamp(throttle, 0.0, 1.0), clamp(brake, 0.0, 1.0),
                clamp(steer, -1.0, 1.0), clamp(boost, 0.0, 1.0));
    }

    private double boostRoom(double station, double v, double seconds) {
        double a = Math.max(0.0, 24.0 - ROLLING - DRAG * v * v);
        double distance = Math.max(2.0, seconds * (v + 0.5 * a * seconds));
        double limit = Math.sqrt(at(speedSquared, advance(station, distance)));
        double engine = 15.0 - ROLLING - DRAG * v * v;
        return limit - Math.max(0.0, v + seconds * engine);
    }

    private double project(double x, double y, double station) {
        int origin = (int) Math.floor(station);
        int span = (int) Math.ceil(14.0 / step);
        double best = Double.POSITIVE_INFINITY, q = station;
        for (int j = origin - span; j <= origin + span; j++) {
            int i = wrap(j), n = wrap(j + 1);
            double dx = lineX[n] - lineX[i], dy = lineY[n] - lineY[i];
            double f = clamp(((x - lineX[i]) * dx + (y - lineY[i]) * dy)
                    / Math.max(0.01, dx * dx + dy * dy), 0.0, 1.0);
            double ex = x - lineX[i] - f * dx, ey = y - lineY[i] - f * dy;
            double ds = (j + f - station) * step;
            double score = ex * ex + ey * ey + 0.0025 * ds * ds;
            if (score < best) {
                best = score;
                q = j + f;
            }
        }
        return q;
    }

    private double advance(double q, double metres) {
        int i = (int) Math.floor(q);
        double f = q - i;
        double size = edge[wrap(i)];
        if (metres >= 0.0) {
            double remaining = size * (1.0 - f);
            if (metres <= remaining) return q + metres / size;
            metres -= remaining;
            for (int j = 0; j < count; j++) {
                size = edge[wrap(++i)];
                if (metres <= size) return i + metres / size;
                metres -= size;
            }
        } else {
            metres = -metres;
            double remaining = size * f;
            if (metres <= remaining) return q - metres / size;
            metres -= remaining;
            for (int j = 0; j < count; j++) {
                size = edge[wrap(--i)];
                if (metres <= size) return i + 1.0 - metres / size;
                metres -= size;
            }
        }
        return i;
    }

    private double at(double[] values, double q) {
        int i = (int) Math.floor(q);
        return mix(values[wrap(i)], values[wrap(i + 1)], q - i);
    }

    private double splineAt(double[] values, double q) {
        int i = (int) Math.floor(q);
        double t = q - i;
        double a = values[wrap(i)], b = values[wrap(i + 1)];
        double d = b - a;
        double m0 = 0.5 * (b - values[wrap(i - 1)]);
        double m1 = 0.5 * (values[wrap(i + 2)] - a);
        return mix(a, b, t) + t * (1.0 - t) * ((1.0 - t) * (m0 - d) - t * (m1 - d));
    }

    private double bend(double[] x, double[] y, int i) {
        int p = wrap(i - 1), n = wrap(i + 1);
        double ax = x[i] - x[p], ay = y[i] - y[p];
        double bx = x[n] - x[i], by = y[n] - y[i];
        return Math.atan2(ax * by - ay * bx, ax * bx + ay * by)
                / Math.max(0.10, 0.5 * (Math.hypot(ax, ay) + Math.hypot(bx, by)));
    }

    private int wrap(int i) {
        int j = i % count;
        return j < 0 ? j + count : j;
    }

    private static double smoothStep(double x) {
        double t = clamp(x, 0.0, 1.0);
        return t * t * (3.0 - 2.0 * t);
    }

    private static double mix(double a, double b, double f) {
        return a + (b - a) * f;
    }

    private static double clamp(double v, double lo, double hi) {
        if (Double.isNaN(v)) return Math.max(lo, Math.min(hi, 0.0));
        return Math.max(lo, Math.min(hi, v));
    }
}
