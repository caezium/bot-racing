import botracing.api.*;

public class RookieDriverAstra62 implements Driver {
    private static final double CRUISE = 35.22;
    private static final double CORNER_ACCEL = 16.907;
    private static final double PLAN_BRAKING = 16.0;

    private int count;
    private double spacing;
    private double halfWidth;
    private double[] speedPlan;
    private double laneOffset;

    private static double clamp(double x, double lo, double hi) {
        if (!Double.isFinite(x)) return 0.0;
        return Math.max(lo, Math.min(hi, x));
    }

    private int wrap(int i) {
        int r = i % count;
        return r < 0 ? r + count : r;
    }

    @Override
    public void init(TrackInfo map) {
        count = map.sampleCount();
        spacing = map.length() / count;
        halfWidth = map.roadWidth() * 0.5;
        speedPlan = new double[count];
        laneOffset = 0.0;

        for (int i = 0; i < count; i++) {
            double k = 0.0;
            for (int j = -2; j <= 2; j++) {
                k += (3 - Math.abs(j)) * Math.abs(map.curvature(wrap(i + j)));
            }
            k /= 9.0;
            speedPlan[i] = Math.min(CRUISE,
                    Math.sqrt(CORNER_ACCEL / Math.max(k, 0.0001)));
        }

        for (int pass = 0; pass < 2; pass++) {
            for (int i = count - 1; i >= 0; i--) {
                double next = speedPlan[wrap(i + 1)];
                speedPlan[i] = Math.min(speedPlan[i],
                        Math.sqrt(next * next + 2.0 * PLAN_BRAKING * spacing));
            }
        }
    }

    private double plannedSpeed(double s) {
        double p = s / spacing;
        int i = (int) Math.floor(p);
        double f = p - i;
        return speedPlan[wrap(i)] * (1.0 - f) + speedPlan[wrap(i + 1)] * f;
    }

    @Override
    public Controls decide(Observation obs) {
        if (!obs.started()) return new Controls(0.0, 0.0, 0.0, 0.0);

        double u = Math.max(0.0, obs.forwardSpeed());
        double safe = Math.min(plannedSpeed(obs.trackS()),
                plannedSpeed(obs.trackS() + 1.0 + 0.16 * u));

        double leftLimit = -Math.min(2.4, 0.48 * halfWidth);
        double rightLimit = -leftLimit;
        double eh = obs.headingError();
        double sn = Math.sin(eh);
        double cs = Math.cos(eh);

        for (int i = 0; i < obs.otherCount(); i++) {
            double x = obs.otherX(i);
            double y = obs.otherY(i);
            double vx = obs.otherVx(i);
            double vy = obs.otherVy(i);

            // Don't converge on the centre while a neighbour still overlaps us.
            double dx = x * cs - y * sn;
            double dxSoon = dx + 0.45 * (vx * cs - vy * sn);
            double dy = x * sn + y * cs;
            if (Math.min(dx, dxSoon) < 5.0 && Math.max(dx, dxSoon) > -5.0
                    && Math.abs(dy) > 0.65 && Math.abs(dy) < 6.5) {
                double neighbourOffset = obs.trackOffset() + dy;
                if (dy > 0.0) rightLimit = Math.min(rightLimit, neighbourOffset - 3.6);
                else leftLimit = Math.max(leftLimit, neighbourOffset + 3.6);
            }

            if (x <= 0.0 || x >= 8.0 + u) continue;
            double closing = Math.max(0.0, -vx);
            double horizon = clamp((x - 2.6) / Math.max(1.0, closing), 0.0, 0.65);
            double futureY = y + horizon * vy;
            if (Math.abs(y) < 3.5 || Math.abs(futureY) < 3.5 || y * futureY < 0.0) {
                double lead = Math.max(0.0, u + vx);
                double gapError = x - 4.6 - 0.50 * u;
                safe = Math.min(safe, Math.max(0.0, lead + 0.8 * gapError));
            }
        }

        double wanted = leftLimit <= rightLimit ? clamp(0.0, leftLimit, rightLimit)
                : 0.5 * (leftLimit + rightLimit);
        double room = Math.min(2.4, 0.48 * halfWidth);
        wanted = clamp(wanted, -room, room);
        laneOffset += clamp(wanted - laneOffset, -0.04, 0.04);

        double look = clamp(5.8 + 0.35 * u, 6.0, 22.0);
        int hi = 1;
        while (hi < 4 && Observation.aheadDistance(hi) < look) hi++;
        double d0 = Observation.aheadDistance(hi - 1);
        double f = clamp((look - d0) / (Observation.aheadDistance(hi) - d0), 0.0, 1.0);
        double x = obs.aheadX(hi - 1) * (1.0 - f) + obs.aheadX(hi) * f;
        double y = obs.aheadY(hi - 1) * (1.0 - f) + obs.aheadY(hi) * f;
        if (laneOffset != 0.0) {
            double h0 = obs.aheadHeading(hi - 1);
            double h1 = obs.aheadHeading(hi);
            x -= laneOffset * ((1.0 - f) * Math.sin(h0) + f * Math.sin(h1));
            y += laneOffset * ((1.0 - f) * Math.cos(h0) + f * Math.cos(h1));
        }

        double desiredYaw = 2.0 * Math.max(3.0, u) * y / Math.max(1.0, x*x + y*y);
        double grip = obs.onRoad() ? 23.0 : 10.35;
        double yawCapacity = Math.min(2.6, Math.min(Math.max(0.3, u / 5.5),
                1.12 * grip / Math.max(1.0, u)));
        double steer = (desiredYaw + 0.12 * (desiredYaw - obs.yawRate())) / yawCapacity;
        if (x <= 0.0) steer = Math.atan2(y, x) * 1.6;

        if (!obs.onRoad()) safe = Math.min(safe, 10.0);
        else if (Math.abs(obs.trackOffset()) > 0.74 * halfWidth)
            safe = Math.min(safe, 19.0);

        double accel = 2.35 * (safe - u) + 0.0071 * u * u + 0.4;
        if (safe < 0.1 && u < 0.5) accel = 0.0;
        return new Controls(clamp(accel / 15.0, 0.0, 1.0),
                clamp(-accel / 30.0, 0.0, 1.0), clamp(steer, -1.0, 1.0), 0.0);
    }
}
