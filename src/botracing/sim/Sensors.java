package botracing.sim;

import botracing.api.Observation;

import java.util.ArrayList;
import java.util.List;

final class Sensors {
        private Sensors() {}

        static Observation observe(Race race, Car me, List<Car> others, int position) {
                Track track = race.track();
                double[] v = new double[Observation.SIZE];
                int tick = race.tick();
                Track.Projection p = me.projection;
                double cos = StrictMath.cos(me.heading), sin = StrictMath.sin(me.heading);

                v[Observation.TICK] = tick;
                v[Observation.STARTED] = race.started() ? 1 : 0;
                v[Observation.COUNTDOWN] = StrictMath.max(0, Race.COUNTDOWN_TICKS - tick);
                v[Observation.X] = me.x;
                v[Observation.Y] = me.y;
                v[Observation.HEADING] = me.heading;
                v[Observation.VX] = me.vx;
                v[Observation.VY] = me.vy;
                v[Observation.SPEED] = me.speed();
                v[Observation.FORWARD_SPEED] = me.forwardSpeed();
                v[Observation.LATERAL_SPEED] = me.lateralSpeed();
                v[Observation.YAW_RATE] = me.yawRate;
                v[Observation.LAP] = me.laps.completedLaps();
                v[Observation.TOTAL_LAPS] = race.config().laps();
                v[Observation.NEXT_GATE] = me.laps.nextGate();
                v[Observation.LAP_PROGRESS] = me.laps.lapFraction(p.s());
                v[Observation.TRACK_S] = p.s();
                v[Observation.TRACK_OFFSET] = p.offset();
                v[Observation.HEADING_ERROR] = MathUtil.wrapAngle(me.heading - p.heading());
                v[Observation.ON_ROAD] = me.onRoad ? 1 : 0;
                v[Observation.BOOST_ENERGY] = me.boostEnergy;
                v[Observation.POSITION] = position;
                v[Observation.CAR_COUNT] = race.cars().size();
                v[Observation.ROAD_HALF_WIDTH] = track.halfWidth();

                for (int i = 0; i < Observation.RAY_COUNT; i++) {
                        double angle = me.heading + StrictMath.toRadians(Observation.rayAngleDegrees(i));
                        v[Observation.RAYS + i] = track.rayToEdge(me.x, me.y, angle, Observation.RAY_MAX);
                }

                // Describe the centerline ahead relative to this car.
                int n = Observation.AHEAD_COUNT;
                for (int i = 0; i < n; i++) {
                        Track.Sample s = track.sample(p.s() + Observation.aheadDistance(i));
                        double dx = s.x() - me.x, dy = s.y() - me.y;
                        v[Observation.AHEAD + i] = s.curvature();
                        v[Observation.AHEAD + n + i] = MathUtil.wrapAngle(s.heading() - me.heading);
                        v[Observation.AHEAD + 2 * n + i] = dx * cos + dy * sin;
                        v[Observation.AHEAD + 3 * n + i] = -dx * sin + dy * cos;
                }

                // Fill the limited rival slots with the nearest cars first.
                List<Car> sorted = new ArrayList<>(others);
                sorted.sort((a, b) -> Double.compare(dist2(me, a), dist2(me, b)));
                int count = StrictMath.min(sorted.size(), Observation.MAX_OTHERS);
                v[Observation.OTHER_COUNT] = count;
                double myDistance = race.raceDistance(me);
                for (int k = 0; k < count; k++) {
                        Car o = sorted.get(k);
                        double dx = o.x - me.x, dy = o.y - me.y, dvx = o.vx - me.vx, dvy = o.vy - me.vy;
                        int base = Observation.OTHERS + k * Observation.OTHER_FIELDS;
                        v[base] = dx * cos + dy * sin;
                        v[base + 1] = -dx * sin + dy * cos;
                        v[base + 2] = dvx * cos + dvy * sin;
                        v[base + 3] = -dvx * sin + dvy * cos;
                        v[base + 4] = race.raceDistance(o) - myDistance;
                        v[base + 5] = o.speed();
                }
                return new Observation(v);
        }

        private static double dist2(Car a, Car b) {
                double dx = a.x - b.x, dy = a.y - b.y;
                return dx * dx + dy * dy;
        }
}
