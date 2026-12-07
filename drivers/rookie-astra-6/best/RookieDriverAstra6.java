import botracing.api.*;

public class RookieDriverAstra6 implements Driver {
    // Small, uniform pace correction toward the 38.65-second suite target.
    private static final double PACE_SCALE = 0.9826;

    private double[] xs;
    private double[] ys;
    private double[] plannedSpeed;
    private int count;
    private double length;
    private double spacing;
    private double halfWidth;

    public void init(TrackInfo map) {
        count = map.sampleCount();
        length = map.length();
        spacing = length / count;
        halfWidth = map.roadWidth() * 0.5;
        xs = map.xs();
        ys = map.ys();
        plannedSpeed = new double[count];

        // Stay on the centreline and preserve reserves in tight corners.
        int neighbourhood = Math.max(1, (int) Math.ceil(2.0 / spacing));
        for (int i = 0; i < count; i++) {
            double curvature = 0.0001;
            for (int j = -neighbourhood; j <= neighbourhood; j++) {
                curvature = Math.max(curvature,
                        Math.abs(map.curvature(wrapIndex(i + j))));
            }
            plannedSpeed[i] = Math.min(42.0, Math.sqrt(18.5 / curvature));
        }

        // Plan early braking and gentle exits, including across the lap boundary.
        for (int pass = 0; pass < 5; pass++) {
            for (int i = count - 1; i >= 0; i--) {
                double next = plannedSpeed[(i + 1) % count];
                plannedSpeed[i] = Math.min(plannedSpeed[i],
                        Math.sqrt(next * next + 2.0 * 18.0 * spacing));
            }
            for (int i = 0; i < count; i++) {
                double previous = plannedSpeed[wrapIndex(i - 1)];
                plannedSpeed[i] = Math.min(plannedSpeed[i],
                        Math.sqrt(previous * previous + 2.0 * 8.0 * spacing));
            }
        }

        for (int i = 0; i < count; i++) {
            plannedSpeed[i] *= PACE_SCALE;
        }
    }

    public Controls decide(Observation obs) {
        if (!obs.started()) {
            return controls(0.0, 0.0, 0.0, 0.0);
        }

        double speed = Math.max(0.0, obs.forwardSpeed());
        double offset = Math.abs(obs.trackOffset());
        double lookahead = 6.0 + 0.38 * speed;

        // Compensate for observation delay and steering response.
        double prediction = 0.08;
        double predictedHeading = obs.heading() + prediction * obs.yawRate();
        double predictedX = obs.x() + prediction * obs.vx();
        double predictedY = obs.y() + prediction * obs.vy();

        double targetS = obs.trackS() + lookahead + speed * prediction;
        double sample = wrappedS(targetS) / spacing;
        int index = Math.min(count - 1, (int) sample);
        int next = (index + 1) % count;
        double fraction = sample - index;
        double targetX = xs[index] + fraction * (xs[next] - xs[index]);
        double targetY = ys[index] + fraction * (ys[next] - ys[index]);

        double dx = targetX - predictedX;
        double dy = targetY - predictedY;
        double c = Math.cos(predictedHeading);
        double s = Math.sin(predictedHeading);
        double forward = c * dx + s * dy;
        double right = -s * dx + c * dy;
        double angle = Math.atan2(right, forward);

        double desiredYaw = 2.0 * Math.max(speed, 1.0) * right
                / Math.max(9.0, forward * forward + right * right);

        if (Math.abs(angle) > 0.9) {
            desiredYaw = 1.5 * angle;
        }
        desiredYaw += 0.10 * (desiredYaw - obs.yawRate());

        double grip = obs.onRoad() ? 23.0 : 23.0 * 0.45;
        double steeringSpeed = Math.max(0.5, Math.abs(obs.forwardSpeed()));
        double yawCapacity = Math.min(steeringSpeed / 5.5,
                Math.min(2.6, 1.12 * grip / Math.max(steeringSpeed, 1.0)));
        double steering = desiredYaw / Math.max(0.08, yawCapacity);

        double safe = Math.min(speedAt(obs.trackS()),
                speedAt(obs.trackS() + 0.18 * speed));

        // Keep room to recover from contacts or unexpected lateral motion.
        double edgeReserve = halfWidth - offset;
        if (edgeReserve < 2.2) {
            safe = Math.min(safe, 12.0 + 7.0 * Math.max(0.0, edgeReserve));
        }
        if (!obs.onRoad()) {
            safe = Math.min(safe, 10.0);
        }
        if (Math.abs(angle) > 0.65) {
            safe = Math.min(safe,
                    Math.max(7.0, 23.0 - 15.0 * Math.abs(angle)));
        }
        if (Math.abs(obs.lateralSpeed()) > 3.0) {
            safe = Math.min(safe, Math.max(10.0, speed - 2.0));
        }

        // Follow rather than weave, allowing for cars crossing our corridor.
        for (int i = 0; i < obs.otherCount(); i++) {
            double ahead = obs.otherX(i);
            double lateral = obs.otherY(i);
            double futureLateral = lateral + 0.65 * obs.otherVy(i);
            double corridorDistance = Math.min(Math.abs(lateral),
                    Math.abs(futureLateral));
            if ((lateral <= 0.0 && futureLateral >= 0.0)
                    || (lateral >= 0.0 && futureLateral <= 0.0)) {
                corridorDistance = 0.0;
            }

            if (ahead > 0.0 && ahead < 70.0 && corridorDistance < 3.8) {
                double otherForward = Math.max(0.0, speed + obs.otherVx(i));
                double followingDistance = 7.0 + 0.75 * speed;
                double brakingLimit = Math.sqrt(otherForward * otherForward
                        + 24.0 * Math.max(0.0, ahead - 6.0));
                safe = Math.min(safe, brakingLimit);

                if (ahead < followingDistance + 8.0) {
                    double followingLimit = otherForward
                            + 0.65 * (ahead - followingDistance);
                    safe = Math.min(safe, Math.max(0.0, followingLimit));
                }
            }
        }

        safe = clamp(safe, 0.0, 42.0 * PACE_SCALE);
        double error = safe - speed;

        double drag = 0.0071 * speed * speed + 0.4;
        double acceleration = 2.2 * error;
        double throttle;
        double brake;

        if (error < -0.45) {
            throttle = 0.0;
            brake = (-acceleration - drag) / 30.0;
        } else {
            throttle = (acceleration + drag) / 15.0;
            brake = 0.0;
        }

        // Avoid engaging reverse while waiting behind traffic.
        if (speed < 0.6 && safe < 0.5) {
            throttle = 0.0;
            brake = 0.0;
        }

        return controls(throttle, brake, steering, 0.0);
    }

    private double speedAt(double trackS) {
        double sample = wrappedS(trackS) / spacing;
        int i = Math.min(count - 1, (int) sample);
        double fraction = sample - i;
        return plannedSpeed[i]
                + fraction * (plannedSpeed[(i + 1) % count] - plannedSpeed[i]);
    }

    private double wrappedS(double trackS) {
        double result = trackS % length;
        return result < 0.0 ? result + length : result;
    }

    private int wrapIndex(int index) {
        int result = index % count;
        return result < 0 ? result + count : result;
    }

    private static Controls controls(double throttle, double brake,
                                     double steering, double boost) {
        return new Controls(clamp(throttle, 0.0, 1.0),
                clamp(brake, 0.0, 1.0),
                clamp(steering, -1.0, 1.0),
                clamp(boost, 0.0, 1.0));
    }

    private static double clamp(double value, double low, double high) {
        if (!Double.isFinite(value)) {
            return 0.0;
        }
        return Math.max(low, Math.min(high, value));
    }
}
