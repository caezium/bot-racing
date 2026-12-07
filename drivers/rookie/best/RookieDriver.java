import botracing.api.*;

public class RookieDriver implements Driver {
    private static final double CORNER_ACCEL = 18.8;
    private static final double PLANNED_BRAKE = 10.5;
    private static final double MAX_THROTTLE = 0.92;
    private static final double BASE_PLANNING_TIME = 35.70;
    private static final double CRUISE_TIME_TRIM = 0.88;
    private static final double DRAG_COEFFICIENT = 0.0071;
    private static final double ROLLING_DRAG = 0.4;
    private static final double ROAD_GRIP = 23.0;

    private double length;
    private double step;
    private double halfWidth;
    private int count;
    private double[] turn;
    private double[] cornerLimit;
    private double[] speedPlan;
    private double courtesyOffset;

    @Override
    public void init(TrackInfo map) {
        length = map.length();
        count = map.sampleCount();
        step = length / count;
        halfWidth = 0.5 * map.roadWidth();
        turn = new double[count];
        cornerLimit = new double[count];
        speedPlan = new double[count];
        courtesyOffset = 0.0;

        int shortSpan = Math.max(1, (int) Math.round(2.0 / step));
        int longSpan = Math.max(shortSpan, (int) Math.round(5.0 / step));
        for (int i = 0; i < count; i++) {
            double local = meanTurn(map, i, shortSpan);
            double broad = meanTurn(map, i, longSpan);
            turn[i] = 0.65 * local + 0.35 * broad;
            double demand = Math.max(Math.abs(broad), 0.92 * Math.abs(local));
            cornerLimit[i] = Math.sqrt(CORNER_ACCEL / Math.max(demand, 0.0001));
        }

        // A low fitted cap identifies a layout where cruise speed, not
        // cornering grip, accounts for much of the deliberately lost time.
        double baseCap = fitCruiseCap(BASE_PLANNING_TIME);
        double cruiseWeight = clamp((40.0 - baseCap) / 6.0, 0.0, 1.0);
        double cap = cruiseWeight > 0.0
                ? fitCruiseCap(BASE_PLANNING_TIME - CRUISE_TIME_TRIM * cruiseWeight)
                : baseCap;
        buildPlan(cap);
    }

    @Override
    public Controls decide(Observation obs) {
        if (!obs.started()) {
            return new Controls(0.0, 0.0, 0.0, 0.0);
        }

        double s = obs.trackS();
        double speed = obs.speed();
        double u = obs.forwardSpeed();
        double forward = Math.max(0.0, u);
        double slip = obs.lateralSpeed();
        double error = angle(obs.headingError());
        double offset = obs.trackOffset();
        double absOffset = Math.abs(offset);
        double sin = Math.sin(error);
        double cos = Math.cos(error);
        double roadLateral = forward * sin + slip * cos;
        double roadForward = Math.max(0.0, forward * cos - slip * sin);

        double planS = s + 0.22 * roadForward;
        double planned = at(speedPlan, planS);
        double target = planned;
        double pressureLeft = 0.0;
        double pressureRight = 0.0;
        double rearLeft = 0.0;
        double rearRight = 0.0;
        double blockLeft = 0.0;
        double blockRight = 0.0;
        double conflictDecel = 0.0;

        for (int i = 0; i < obs.otherCount(); i++) {
            double x = obs.otherX(i);
            double y = obs.otherY(i);
            if (x < -38.0 || x > 50.0 || Math.abs(y) > 12.0) {
                continue;
            }
            // Do not yield to cars on a neighboring stretch of track.
            if (Math.abs(obs.otherGap(i) - x) > 20.0 && x * x + y * y > 36.0) {
                continue;
            }

            double vx = obs.otherVx(i);
            double vy = obs.otherVy(i);
            double closing = -vx;
            double horizon = clamp((x - 2.8) / Math.max(4.0, closing), 0.0, 0.85);
            double projectedY = y + horizon * vy;
            double corridor = y * projectedY <= 0.0
                    ? 0.0 : Math.min(Math.abs(y), Math.abs(projectedY));

            if (x > 0.0 && corridor < 3.7) {
                double leadSpeed = Math.max(0.0, forward - closing);
                double preferredGap = 6.0 + 0.37 * forward;
                double followSpeed = leadSpeed + (x - preferredGap) / 1.10;
                double weight = clamp((3.7 - corridor) / 1.1, 0.0, 1.0);
                double followTarget = clamp(followSpeed, 0.0, planned);
                target = Math.min(target, planned + weight * (followTarget - planned));

                if (closing > 0.0 && corridor < 2.9 && x < 4.0 + 0.70 * closing) {
                    double allowedClosing = Math.max(0.0, x - 3.2) / 0.70;
                    double urgentTarget = leadSpeed + allowedClosing
                            - 0.45 * Math.max(0.0, closing - allowedClosing);
                    target = Math.min(target, Math.max(0.0, urgentTarget));
                }
                if (x < 3.3 && Math.abs(y) < 2.65) {
                    target = Math.min(target, leadSpeed);
                }

                // Check lateral overlap when the front-to-back gap closes.
                // A car already moving clear should not trigger hard braking.
                if (closing > 1.2) {
                    double untilOverlap = Math.max(0.0, x - 2.8) / closing;
                    if (untilOverlap < 0.75) {
                        double atOverlap = Math.abs(y + untilOverlap * vy);
                        double overlap = clamp((3.15 - atOverlap) / 0.65, 0.0, 1.0);
                        double stoppingRoom = Math.max(0.65, x - 3.0 - 0.15 * closing);
                        double needed = 0.5 * closing * closing / stoppingRoom;
                        conflictDecel = Math.max(conflictDecel,
                                overlap * clamp(needed, 0.0, 23.0));
                    }
                }
            }

            double nearY = y + 0.25 * vy;
            if (x > -14.0 && x < 13.0 && Math.abs(nearY) < 5.5) {
                double longitudinal = x < 0.0
                        ? clamp((14.0 + x) / 10.0, 0.0, 1.0)
                        : clamp((13.0 - x) / 10.0, 0.0, 1.0);
                double pressure = longitudinal
                        * clamp((5.5 - Math.abs(nearY)) / 3.0, 0.0, 1.0);
                if (nearY < -0.45) {
                    pressureLeft = Math.max(pressureLeft, pressure);
                } else if (nearY > 0.45) {
                    pressureRight = Math.max(pressureRight, pressure);
                }
            }

            // Check that the side we would move into will remain clear.
            double nearX = x + 0.55 * vx;
            double sideY = y + 0.55 * vy;
            if (nearX > -6.5 && nearX < 10.0) {
                double block = clamp((5.8 - Math.abs(sideY)) / 2.0, 0.0, 1.0);
                if (sideY < -0.55) {
                    blockLeft = Math.max(blockLeft, block);
                } else if (sideY > 0.55) {
                    blockRight = Math.max(blockRight, block);
                }
            }

            // Start making room before a faster car reaches our bumper.
            if (x < -2.8 && vx > 0.8) {
                double approach = (-x - 2.8) / vx;
                double passY = y + Math.min(approach, 0.65) * vy;
                double request = clamp((3.0 - approach) / 1.65, 0.0, 1.0)
                        * clamp((4.0 - Math.abs(passY)) / 1.8, 0.0, 1.0);
                // Offer the left by default. If the car has already picked
                // the right, leave it there rather than crossing its path.
                if (passY > 1.15) {
                    rearRight = Math.max(rearRight, request);
                } else {
                    rearLeft = Math.max(rearLeft, request);
                }
            }
        }

        double roomOffset = Math.min(1.40, 0.25 * halfWidth)
                * (pressureLeft - pressureRight);
        double bend = Math.max(Math.abs(at(turn, s - 0.35 * roadForward)),
                Math.abs(at(turn, s + 0.50 * roadForward)));
        double yieldRoom = Math.min(3.0, 0.46 * halfWidth)
                * clamp((0.026 - bend) / 0.016, 0.0, 1.0);
        double rearBias = rearLeft * (1.0 - blockRight)
                - rearRight * (1.0 - blockLeft);
        roomOffset += rearBias * Math.max(0.0, yieldRoom - Math.abs(roomOffset));
        roomOffset = clamp(roomOffset * (roomOffset > 0.0 ? 1.0 - blockRight
                        : 1.0 - blockLeft),
                -0.46 * halfWidth, 0.46 * halfWidth);
        if (!obs.onRoad() || absOffset > 0.55 * halfWidth) {
            roomOffset = 0.0;
        }
        double roomRate = Math.abs(roomOffset) > Math.abs(courtesyOffset) ? 0.045 : 0.025;
        courtesyOffset += roomRate * (roomOffset - courtesyOffset);

        double outward = offset * roadLateral > 0.0 ? Math.abs(roadLateral) : 0.0;
        double edgeUse = (absOffset + 0.35 * outward) / Math.max(halfWidth, 0.5);
        if (edgeUse > 0.58) {
            double weight = clamp((edgeUse - 0.58) / 0.42, 0.0, 1.0);
            target = Math.min(target, planned + weight * (Math.min(planned, 13.0) - planned));
        }
        if (!obs.onRoad()) {
            target = Math.min(target, 9.0);
        }
        if (Math.abs(error) > 0.65) {
            target = Math.min(target, clamp(23.0 - 13.0 * Math.abs(error), 6.0, 15.0));
        }
        if (Math.abs(slip) > 2.5) {
            target = Math.min(target, Math.max(8.0, speed - 0.9 * Math.abs(slip)));
        }

        double lookahead = 4.5 + 0.53 * roadForward;
        double centering = Math.atan2(courtesyOffset - offset - 0.12 * roadLateral, lookahead);
        double slipAngle = Math.atan2(slip, Math.max(5.0, forward));
        double desiredError = clamp(centering, -0.72, 0.72)
                - clamp(0.55 * slipAngle, -0.25, 0.25);

        double k = at(turn, s + 0.18 * roadForward);
        double ff = k * roadForward / clamp(1.0 - k * offset, 0.75, 1.25);
        double grip = obs.onRoad() ? ROAD_GRIP : 0.45 * ROAD_GRIP;
        double absU = Math.abs(u);
        double yawAuthority = Math.min(absU / 5.5,
                Math.min(2.6, 1.12 * grip / Math.max(absU, 1.0)));
        double yawCommand = ff + 3.25 * angle(desiredError - error)
                + 0.14 * (ff - obs.yawRate());
        double steer = yawCommand / Math.max(yawAuthority, 0.35);

        double next = at(speedPlan, planS + 3.0);
        double slopeAccel = (next * next - planned * planned) / 6.0;
        double feedForward = 0.65 * clamp(slopeAccel, -PLANNED_BRAKE, 3.0);
        if (target < planned - 0.4) {
            feedForward = Math.min(0.0, feedForward);
        }

        double drag = ROLLING_DRAG + DRAG_COEFFICIENT * speed * speed;
        if (!obs.onRoad()) {
            drag += 0.55 * forward;
        }
        double effort = 3.6 * (target - speed) + feedForward + drag;
        if (conflictDecel > 0.0) {
            effort = Math.min(effort, -conflictDecel);
        }

        double throttle = clamp(effort / 15.0, 0.0, MAX_THROTTLE);
        double brake = clamp(-effort / 30.0, 0.0, 0.85);
        if (forward < 2.0 && speed < 3.0 && target > 3.5 && conflictDecel == 0.0) {
            brake = 0.0;
            throttle = Math.max(throttle, 0.32);
        } else if (u < 0.65) {
            brake = 0.0;
            if (target < 0.65 || conflictDecel > 0.0) {
                throttle = 0.0;
            }
        }

        return new Controls(clamp(throttle, 0.0, 1.0),
                clamp(brake, 0.0, 1.0), clamp(steer, -1.0, 1.0), 0.0);
    }

    private double fitCruiseCap(double targetTime) {
        double low = 24.0;
        double high = 44.0;
        for (int i = 0; i < 13; i++) {
            double cap = 0.5 * (low + high);
            buildPlan(cap);
            if (estimateLapTime() > targetTime) {
                low = cap;
            } else {
                high = cap;
            }
        }
        return 0.5 * (low + high);
    }

    private void buildPlan(double cap) {
        for (int i = 0; i < count; i++) {
            double v = Math.min(cap, cornerLimit[i]);
            speedPlan[i] = v * v;
        }

        double brakingRoom = 2.0 * PLANNED_BRAKE * step;
        // The second sweep carries braking requirements across the lap seam.
        for (int pass = 0; pass < 2; pass++) {
            for (int i = count - 1; i >= 0; i--) {
                int next = i + 1 == count ? 0 : i + 1;
                speedPlan[i] = Math.min(speedPlan[i], speedPlan[next] + brakingRoom);
            }
        }
        for (int i = 0; i < count; i++) {
            speedPlan[i] = Math.sqrt(speedPlan[i]);
        }
    }

    private double estimateLapTime() {
        double terminalSq = (15.0 * MAX_THROTTLE - ROLLING_DRAG) / DRAG_COEFFICIENT;
        double gain = -Math.expm1(-2.0 * DRAG_COEFFICIENT * step);
        double time = 0.0;
        double v = 0.0;
        for (int i = 0; i < count; i++) {
            double nextCap = speedPlan[i + 1 == count ? 0 : i + 1];
            double vSq = v * v;
            double reachableSq = vSq + (terminalSq - vSq) * gain;
            double next = Math.min(nextCap, Math.sqrt(Math.max(0.0, reachableSq)));
            time += 2.0 * step / Math.max(0.1, v + next);
            v = next;
        }
        return time;
    }

    private double meanTurn(TrackInfo map, int i, int span) {
        int a = wrap(i - span);
        int b = wrap(i + span);
        return angle(map.heading(b) - map.heading(a)) / (2.0 * span * step);
    }

    private int wrap(int i) {
        int j = i % count;
        return j < 0 ? j + count : j;
    }

    private double at(double[] values, double s) {
        double p = (s % length) / step;
        if (p < 0.0) {
            p += count;
        }
        int i = Math.min(count - 1, (int) p);
        int j = i + 1 == count ? 0 : i + 1;
        return values[i] + (p - i) * (values[j] - values[i]);
    }

    private static double angle(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    private static double clamp(double v, double lo, double hi) {
        if (Double.isNaN(v)) {
            return 0.0;
        }
        return Math.max(lo, Math.min(hi, v));
    }
}
