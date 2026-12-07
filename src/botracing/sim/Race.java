package botracing.sim;

import botracing.api.Controls;
import botracing.api.Driver;
import botracing.api.Observation;
import botracing.api.TrackInfo;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

public final class Race {
        public static final int TICKS_PER_SECOND = 60;
        public static final double DT = 1.0 / TICKS_PER_SECOND;
        public static final int COUNTDOWN_TICKS = 180;

        public record Entrant(String name, Driver driver) {}

        private final Track track;
        private final RaceConfig config;
        private final List<Car> cars = new ArrayList<>();
        private final List<DriverSlot> slots = new ArrayList<>();
        private final List<Car> standings = new ArrayList<>();
        private final boolean[][] touching;
        private final List<String> events = new ArrayList<>();
        private int tick;

        public Race(Track track, RaceConfig config, List<Entrant> entrants) {
                this.track = track;
                this.config = config;
                for (int i = 0; i < entrants.size(); i++) {
                        Entrant e = entrants.get(i);
                        cars.add(new Car(i, e.name(), track));
                        slots.add(new DriverSlot(e.driver(), e.name(), config.budget()));
                }
                touching = new boolean[cars.size()][cars.size()];
                placeGrid();
                TrackInfo info = track.toInfo(config.laps());
                for (int i = 0; i < cars.size(); i++) {
                        if (!slots.get(i).init(info)) disqualify(cars.get(i), slots.get(i).problem());
                }
                updateStandings();
        }

        // Use the same seed to reproduce the starting positions.
        private void placeGrid() {
                SeededRandom random = new SeededRandom(config.seed());
                List<Car> order = new ArrayList<>(cars);
                if (config.shuffleGrid()) {
                        for (int i = order.size() - 1; i > 0; i--) Collections.swap(order, i, random.nextInt(i + 1));
                }
                for (int slot = 0; slot < order.size(); slot++) {
                        Car car = order.get(slot);
                        int row = slot / 2;
                        double side = order.size() == 1 ? (random.nextDouble() * 4 - 2) : (slot % 2 == 0 ? -3.2 : 3.2);
                        Track.Sample s = track.sample(track.length() - 6 - row * 9 - (slot % 2) * 3);
                        double nx = -StrictMath.sin(s.heading()), ny = StrictMath.cos(s.heading());
                        car.x = s.x() + nx * side;
                        car.y = s.y() + ny * side;
                        car.heading = MathUtil.wrapAngle(s.heading() + (random.nextDouble() - 0.5) * 0.04);
                        car.projection = track.project(car.x, car.y);
                        car.onRoad = StrictMath.abs(car.projection.offset()) <= track.halfWidth();
                }
        }

        public void stepRace() {
                if (isOver()) return;

                // Take every snapshot before asking any driver to act.
                List<Car> racing = new ArrayList<>();
                for (Car c : cars) if (c.isActive()) racing.add(c);
                List<Observation> observations = new ArrayList<>();
                for (Car c : racing) {
                        List<Car> others = new ArrayList<>(racing);
                        others.remove(c);
                        observations.add(Sensors.observe(this, c, others, standings.indexOf(c) + 1));
                }

                Controls[] decisions = new Controls[cars.size()];
                for (int k = 0; k < racing.size(); k++) {
                        Car c = racing.get(k);
                        DriverSlot slot = slots.get(c.index);
                        Controls d = slot.decide(observations.get(k), tick);
                        if (d == null) disqualify(c, slot.problem());
                        decisions[c.index] = d;
                }

                // Cars can make decisions before the green light but cannot move.
                if (tick >= COUNTDOWN_TICKS) {
                        if (tick == COUNTDOWN_TICKS) {
                                for (Car c : cars) {
                                        c.laps.start(tick);
                                        c.lastProgressTick = tick;
                                }
                        }
                        physics();
                }

                // Save these controls for the next tick.
                for (Car c : cars) if (decisions[c.index] != null) c.pending = decisions[c.index];
                tick++;
        }

        private void physics() {
                int now = tick + 1;
                for (Car c : cars) {
                        // A player can park to spectate without holding up the race.
                        if (c.parked) continue;
                        if (c.status == Car.Status.RUNNING) {
                                c.applied = c.pending;
                        } else if (c.status == Car.Status.FINISHED) {
                                c.applied = new Controls(0, 0.3, 0);
                        } else {
                                continue;
                        }
                        double ox = c.x, oy = c.y;
                        boolean reset = c.resetRequested;
                        if (reset) {
                                resetToTrack(c);
                        } else {
                                CarPhysics.step(c, c.applied, DT);
                                handleWall(c);
                        }
                        c.projection = track.project(c.x, c.y);
                        c.onRoad = StrictMath.abs(c.projection.offset()) <= track.halfWidth();
                        if (c.status != Car.Status.RUNNING) continue;
                        c.distanceDriven += StrictMath.hypot(c.x - ox, c.y - oy);
                        c.topSpeed = StrictMath.max(c.topSpeed, c.speed());
                        if (!c.onRoad) c.offRoadTicks++;
                        if (!reset && c.laps.update(ox, oy, c.x, c.y, now)) lapCompleted(c);
                }
                collisions();
                for (Car c : cars) {
                        if (!c.isActive()) continue;
                        double distance = raceDistance(c);
                        if (distance > c.bestProgress + 1) {
                                c.bestProgress = distance;
                                c.lastProgressTick = now;
                        }
                        if (now - c.lastProgressTick > config.noProgressTicks()) {
                                retire(c, "no progress for " + config.noProgressTicks() + " ticks");
                        } else if (c.laps.currentLapTicks(now) > config.maxTicksPerLap()) {
                                retire(c, "lap not finished within " + config.maxTicksPerLap() + " ticks");
                        }
                }
                updateStandings();
        }

        private void resetToTrack(Car c) {
                Track.Projection p = track.project(c.x, c.y);
                c.x = p.x();
                c.y = p.y();
                c.heading = p.heading();
                c.vx = c.vy = c.yawRate = c.appliedSteer = 0;
                c.resetRequested = false;
                c.resets++;
                events.add("tick " + tick + ": " + c.name + " reset to track");
        }

        private void handleWall(Car c) {
                Track.Projection p = track.project(c.x, c.y);
                double limit = track.wallDistance() - Car.RADIUS;
                double off = p.offset();
                boolean hit = StrictMath.abs(off) > limit;
                if (hit) {
                        double side = StrictMath.signum(off);
                        double nx = -StrictMath.sin(p.heading()) * side, ny = StrictMath.cos(p.heading()) * side;
                        double push = StrictMath.abs(off) - limit;
                        c.x -= nx * push;
                        c.y -= ny * push;
                        double into = c.vx * nx + c.vy * ny;
                        if (into > 0) {
                                c.vx -= into * nx * 1.2;
                                c.vy -= into * ny * 1.2;
                        }
                        c.vx *= 0.97;
                        c.vy *= 0.97;
                        c.yawRate *= 0.6;
                        if (!c.touchingWall && c.status == Car.Status.RUNNING) c.wallHits++;
                }
                c.touchingWall = hit;
        }

        private void collisions() {
                for (int i = 0; i < cars.size(); i++) {
                        for (int j = i + 1; j < cars.size(); j++) {
                                Car a = cars.get(i), b = cars.get(j);
                                if (!a.isActive() || !b.isActive()) {
                                        touching[i][j] = false;
                                        continue;
                                }
                                double dx = b.x - a.x, dy = b.y - a.y;
                                double d = StrictMath.hypot(dx, dy), min = 2 * Car.RADIUS;
                                if (d >= min) {
                                        touching[i][j] = false;
                                        continue;
                                }
                                double nx = d > 1e-9 ? dx / d : StrictMath.cos(a.heading), ny = d > 1e-9 ? dy / d : StrictMath.sin(a.heading);
                                double push = (min - d) / 2;
                                a.x -= nx * push;
                                a.y -= ny * push;
                                b.x += nx * push;
                                b.y += ny * push;
                                double closing = (b.vx - a.vx) * nx + (b.vy - a.vy) * ny;
                                if (closing < 0) {
                                        double impulse = -(1 + 0.3) * closing / 2;
                                        a.vx -= impulse * nx;
                                        a.vy -= impulse * ny;
                                        b.vx += impulse * nx;
                                        b.vy += impulse * ny;
                                }
                                if (!touching[i][j]) {

                                        // Compare lap progress to decide which car was behind.
                                        double gap = raceDistance(a) - raceDistance(b);
                                        if (StrictMath.abs(gap) < 1.5) {
                                                scale(a, 0.97);
                                                scale(b, 0.97);
                                        } else if (gap > 0) {
                                                scale(a, 0.99);
                                                scale(b, 0.95);
                                        } else {
                                                scale(a, 0.95);
                                                scale(b, 0.99);
                                        }
                                        a.contacts++;
                                        b.contacts++;
                                        events.add("tick " + tick + ": contact " + a.name + " / " + b.name);
                                }
                                touching[i][j] = true;
                                a.projection = track.project(a.x, a.y);
                                b.projection = track.project(b.x, b.y);
                        }
                }
        }

        private static void scale(Car c, double f) {
                c.vx *= f;
                c.vy *= f;
        }

        private void lapCompleted(Car c) {
                List<Double> laps = c.laps.lapTicks();
                double lapTicks = laps.get(laps.size() - 1);
                events.add(String.format(java.util.Locale.ROOT, "tick %d: %s lap %d %.3fs", tick, c.name, laps.size(), lapTicks / TICKS_PER_SECOND));
                if (c.laps.completedLaps() >= config.laps()) {
                        c.status = Car.Status.FINISHED;
                        c.finishTick = COUNTDOWN_TICKS + sum(laps);
                        events.add("tick " + tick + ": " + c.name + " finished");
                }
        }

        private static double sum(List<Double> values) {
                double total = 0;
                for (double v : values) total += v;
                return total;
        }

        private void disqualify(Car c, String reason) {
                c.status = Car.Status.DISQUALIFIED;
                c.statusReason = reason;
                c.vx = c.vy = c.yawRate = 0;
                events.add("tick " + tick + ": " + c.name + " disqualified (" + reason + ")");
        }

        private void retire(Car c, String reason) {
                c.status = Car.Status.RETIRED;
                c.statusReason = reason;
                c.vx = c.vy = c.yawRate = 0;
                events.add("tick " + tick + ": " + c.name + " retired (" + reason + ")");
        }

        // Finishers must come first, even if another car is still running.
        private void updateStandings() {
                standings.clear();
                standings.addAll(cars);
                standings.sort(Comparator
                                .comparingInt((Car c) -> statusRank(c.status))
                                .thenComparingDouble(c -> c.status == Car.Status.FINISHED ? c.finishTick : -raceDistance(c))
                                .thenComparingInt(c -> c.index));
        }

        private static int statusRank(Car.Status status) {
                return switch (status) {
                        case FINISHED -> 0;
                        case RUNNING -> 1;
                        case RETIRED -> 2;
                        case DISQUALIFIED -> 3;
                };
        }

        public double raceDistance(Car c) {
                return c.laps.raceDistance(c.projection.s());
        }

        public void requestReset(int carIndex) {
                Car c = cars.get(carIndex);
                if (c.isActive() && tick >= COUNTDOWN_TICKS) c.resetRequested = true;
        }

        // Clear old controls so the car stays where it stopped.
        public void setParked(int carIndex, boolean parked) {
                Car car = cars.get(carIndex);
                car.parked = parked;
                car.vx = car.vy = car.yawRate = car.appliedSteer = 0;
                car.pending = car.applied = Controls.COAST;
                car.resetRequested = false;
                car.lastProgressTick = tick;
        }

        // Replays compare each tick so a mismatch cannot hide in the final time.
        public long stateHash() {
                long h = 0xCBF29CE484222325L ^ tick;
                for (Car c : cars) {
                        double[] values = {c.x, c.y, c.heading, c.vx, c.vy, c.yawRate, c.boostEnergy, c.appliedSteer,
                                        c.applied.throttle, c.applied.brake, c.applied.steering, c.applied.boost,
                                        c.pending.throttle, c.pending.brake, c.pending.steering, c.pending.boost};
                        for (double v : values) h = mix(h, Double.doubleToRawLongBits(v));
                        h = mix(h, c.status.ordinal() * 31L + c.laps.nextGate() * 1009L + c.laps.completedLaps());
                        if (c.parked) h = mix(h, 1L);
                }
                return h;
        }

        private static long mix(long h, long value) {
                h ^= value;
                h *= 0x100000001B3L;
                return h ^ (h >>> 29);
        }

        public boolean isOver() {
                for (Car c : cars) if (c.isActive()) return false;
                return true;
        }

        public Track track() { return track; }
        public RaceConfig config() { return config; }
        public int tick() { return tick; }
        public boolean started() { return tick >= COUNTDOWN_TICKS; }

        public double raceSeconds() { return StrictMath.max(0, tick - COUNTDOWN_TICKS) * DT; }
        public List<Car> cars() { return Collections.unmodifiableList(cars); }
        public List<Car> standings() { return Collections.unmodifiableList(standings); }
        public DriverSlot slot(int index) { return slots.get(index); }
        public List<String> events() { return Collections.unmodifiableList(events); }
}
