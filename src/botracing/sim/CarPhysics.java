package botracing.sim;

import botracing.api.Controls;

public final class CarPhysics {

        // Acceleration values are in metres per second squared.
        public static final double ENGINE = 15;

        public static final double BOOST = 9;

        public static final double BRAKE = 30;

        public static final double DRAG = 0.0071;

        public static final double ROLLING = 0.4;

        public static final double LOOSE_DRAG = 0.55;

        public static final double GRIP = 23;

        public static final double LOOSE_GRIP = 0.45;

        public static final double MIN_RADIUS = 5.5;

        public static final double MAX_YAW = 2.6;

        public static final double OVERSTEER = 1.12;

        public static final double REVERSE_SPEED = 7;

        public static final double BOOST_DRAIN = 0.45, BOOST_REGEN = 0.07;

        private CarPhysics() {}

        public static void step(Car car, Controls c, double dt) {
                double grip = GRIP * (car.onRoad ? 1 : LOOSE_GRIP);
                double cos = StrictMath.cos(car.heading), sin = StrictMath.sin(car.heading);
                double u = car.vx * cos + car.vy * sin;
                double v = -car.vx * sin + car.vy * cos;

                car.appliedSteer = MathUtil.approach(car.appliedSteer, c.steering, dt * 8);

                double absU = StrictMath.abs(u);
                // Limit turning at high speed so the car can hold the road.
                double maxYaw = StrictMath.min(StrictMath.min(absU / MIN_RADIUS, MAX_YAW), OVERSTEER * grip / StrictMath.max(absU, 1));
                double targetYaw = car.appliedSteer * maxYaw * (u >= 0 ? 1 : -1);
                car.yawRate += (targetYaw - car.yawRate) * StrictMath.min(1, dt * 14);
                car.heading = MathUtil.wrapAngle(car.heading + car.yawRate * dt);

                double newCos = StrictMath.cos(car.heading), newSin = StrictMath.sin(car.heading);
                // Turning the car does not instantly turn its velocity.
                double vxw = u * cos - v * sin, vyw = u * sin + v * cos;
                u = vxw * newCos + vyw * newSin;
                v = -vxw * newSin + vyw * newCos;

                // Any sideways speed that grip cannot remove becomes a slide.
                double gripStep = grip * dt;
                v = StrictMath.abs(v) <= gripStep ? 0 : v - StrictMath.signum(v) * gripStep;

                boolean boosting = c.boost > 0 && car.boostEnergy > 0 && u > -0.5;
                double accel = c.throttle * ENGINE + (boosting ? c.boost * BOOST : 0);
                if (c.brake > 0) {
                        if (u > 0.5) accel -= c.brake * BRAKE;
                        else if (c.throttle < 0.05) accel = u > -REVERSE_SPEED ? -c.brake * 6 : 0;
                }
                accel -= DRAG * u * StrictMath.abs(u);
                if (!car.onRoad) accel -= LOOSE_DRAG * u;
                if (StrictMath.abs(u) > 0.05) accel -= ROLLING * StrictMath.signum(u);
                double newU = u + accel * dt;

                // Braking to a stop should not suddenly reverse the car.
                if (u > 0 && newU < 0 && !(c.brake > 0 && c.throttle < 0.05 && u <= 0.5)) newU = 0;
                if (u < 0 && newU > 0 && c.throttle < 0.05) newU = 0;
                u = newU;

                if (boosting) car.boostEnergy = StrictMath.max(0, car.boostEnergy - c.boost * BOOST_DRAIN * dt);
                else car.boostEnergy = StrictMath.min(1, car.boostEnergy + BOOST_REGEN * dt);

                car.vx = u * newCos - v * newSin;
                car.vy = u * newSin + v * newCos;
                car.x += car.vx * dt;
                car.y += car.vy * dt;
        }
}
