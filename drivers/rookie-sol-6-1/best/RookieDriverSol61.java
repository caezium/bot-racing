import botracing.api.*;

public class RookieDriverSol61 implements Driver {
    private static final double CORNER_ACCELERATION = 18.45;
    private static final double CRUISE_SPEED = 39.4;

    private double[] speeds;
    private double length;
    private double spacing;
    private double halfWidth;
    private int count;

    public void init(TrackInfo map) {
        count = map.sampleCount();
        length = map.length();
        spacing = length / Math.max(1, count);
        halfWidth = map.roadWidth() * 0.5;
        speeds = new double[count];

        if (count == 0 || spacing <= 0.0) {
            return;
        }

        int neighborhood = Math.max(1, (int) Math.ceil(2.0 / spacing));
        for (int i = 0; i < count; i++) {
            double curvature = 0.0;
            for (int j = -neighborhood; j <= neighborhood; j++) {
                curvature = Math.max(curvature,
                    Math.abs(map.curvature(wrapIndex(i + j))));
            }

            speeds[i] = clamp(
                Math.sqrt(CORNER_ACCELERATION
                    / Math.max(curvature, 0.0001)),
                7.0, CRUISE_SPEED
            );
        }

        // Retain early braking and restrained corner-exit acceleration.
        for (int pass = 0; pass < 4; pass++) {
            for (int i = count - 1; i >= 0; i--) {
                int next = (i + 1) % count;
                speeds[i] = Math.min(speeds[i],
                    Math.sqrt(speeds[next] * speeds[next]
                        + 32.0 * spacing));
            }

            for (int i = 0; i < count; i++) {
                int previous = wrapIndex(i - 1);
                speeds[i] = Math.min(speeds[i],
                    Math.sqrt(speeds[previous] * speeds[previous]
                        + 18.0 * spacing));
            }
        }
    }

    public Controls decide(Observation obs) {
        if (!obs.started()) {
            return controls(0.0, 0.0, 0.0);
        }

        double speed = Math.max(0.0, obs.forwardSpeed());
        double lookahead = clamp(5.0 + 0.30 * speed, 7.0, 18.0);

        // Follow the centreline rather than adopting a racing line.
        double targetX = obs.aheadX(0);
        double targetY = obs.aheadY(0);
        for (int i = 1; i < 16; i++) {
            double d0 = Observation.aheadDistance(i - 1);
            double d1 = Observation.aheadDistance(i);
            if (lookahead <= d1) {
                double fraction = clamp(
                    (lookahead - d0) / (d1 - d0), 0.0, 1.0);
                targetX = obs.aheadX(i - 1)
                    + fraction * (obs.aheadX(i) - obs.aheadX(i - 1));
                targetY = obs.aheadY(i - 1)
                    + fraction * (obs.aheadY(i) - obs.aheadY(i - 1));
                break;
            }
        }

        double distanceSquared = Math.max(16.0,
            targetX * targetX + targetY * targetY);
        double requestedYaw = speed * 2.0 * targetY / distanceSquared;
        requestedYaw -= 0.10 * obs.lateralSpeed()
            / Math.max(5.0, lookahead);

        double yawLimit = Math.min(
            Math.min(Math.max(speed, 1.0) / 5.5, 2.6),
            25.76 / Math.max(speed, 1.0)
        );

        double steering;
        if (speed < 4.0) {
            steering = 1.8 * Math.atan2(targetY, targetX);
        } else {
            steering = (requestedYaw
                + 0.10 * (requestedYaw - obs.yawRate()))
                / Math.max(0.15, yawLimit);
        }

        double planningS = obs.trackS() + 3.0 + 0.16 * speed;
        double safeSpeed = speedAt(planningS);

        // Independent preview protects against upcoming sharp curvature.
        for (int i = 0; i < 16; i++) {
            double curvature = Math.abs(obs.aheadCurvature(i));
            double cornerSpeed = Math.sqrt(
                CORNER_ACCELERATION / Math.max(curvature, 0.0001));
            double distance = Math.max(
                0.0, Observation.aheadDistance(i) - 6.0);
            safeSpeed = Math.min(safeSpeed,
                Math.sqrt(cornerSpeed * cornerSpeed + 32.0 * distance));
        }

        double margin = halfWidth - Math.abs(obs.trackOffset());
        if (margin < 1.7) {
            safeSpeed = Math.min(safeSpeed, 16.0);
        }
        if (!obs.onRoad()) {
            safeSpeed = Math.min(safeSpeed, 8.0);
        }
        if (Math.abs(obs.headingError()) > 0.65) {
            safeSpeed = Math.min(safeSpeed, 13.0);
        }

        // Follow patiently, leaving a generous gap instead of forcing a pass.
        boolean following = false;
        for (int i = 0; i < obs.otherCount(); i++) {
            double x = obs.otherX(i);
            double y = Math.abs(obs.otherY(i));
            if (x > 0.0 && x < 55.0 && y < 3.8) {
                double leaderSpeed = Math.max(
                    0.0, speed + obs.otherVx(i));
                double desiredGap = 6.0 + 0.40 * speed;
                double followingSpeed = Math.max(
                    0.0, leaderSpeed + 0.65 * (x - desiredGap));
                if (followingSpeed < safeSpeed) {
                    safeSpeed = followingSpeed;
                    following = true;
                }
            }
        }

        double profileSlope = (speedAt(planningS + 3.0)
            - speedAt(planningS - 3.0)) / 6.0;
        double feedForward = clamp(speed * profileSlope, -16.0, 7.0);
        if (following || margin < 1.7 || !obs.onRoad()) {
            feedForward = Math.min(0.0, feedForward);
        }

        double desiredAcceleration =
            2.2 * (safeSpeed - speed) + feedForward;
        double drag = 0.0071 * speed * speed + 0.4;
        double engineRequest = desiredAcceleration + drag;

        double throttle = 0.0;
        double brake = 0.0;
        if (engineRequest >= 0.0) {
            throttle = clamp(engineRequest / 15.0, 0.0, 0.95);
        } else if (speed > 0.8) {
            brake = clamp(-engineRequest / 30.0, 0.0, 1.0);
        }

        return controls(throttle, brake, steering);
    }

    private double speedAt(double s) {
        if (count == 0 || length <= 0.0 || spacing <= 0.0) {
            return 20.0;
        }

        double wrapped = s % length;
        if (wrapped < 0.0) {
            wrapped += length;
        }

        double index = wrapped / spacing;
        int first = Math.min(count - 1, (int) index);
        int second = (first + 1) % count;
        double fraction = clamp(index - first, 0.0, 1.0);
        return speeds[first]
            + fraction * (speeds[second] - speeds[first]);
    }

    private int wrapIndex(int index) {
        int result = index % count;
        return result < 0 ? result + count : result;
    }

    private Controls controls(double throttle, double brake, double steering) {
        return new Controls(
            clamp(throttle, 0.0, 1.0),
            clamp(brake, 0.0, 1.0),
            clamp(steering, -1.0, 1.0),
            0.0
        );
    }

    private static double clamp(double value, double low, double high) {
        if (!Double.isFinite(value)) {
            return 0.0;
        }
        return Math.max(low, Math.min(high, value));
    }
}
