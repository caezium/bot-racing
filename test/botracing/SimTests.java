package botracing;

import botracing.api.Controls;
import botracing.api.Driver;
import botracing.api.Observation;
import botracing.api.TrackInfo;
import botracing.drivers.CenterlineDriver;
import botracing.drivers.DriverRegistry;
import botracing.drivers.RacingLineDriver;
import botracing.game.GameApp;
import botracing.game.RaceScreen;
import botracing.sim.Car;
import botracing.sim.LapTracker;
import botracing.sim.Race;
import botracing.sim.RaceConfig;
import botracing.sim.Track;
import botracing.sim.TrackLibrary;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Function;

/** Simulator, contract and lap-gate checks. */
final class SimTests {
    private SimTests() {}

    /** A driver whose decisions come from a function (handy for contract tests). */
    static final class ScriptDriver implements Driver {
        private final Function<Observation, Controls> script;

        ScriptDriver(Function<Observation, Controls> script) { this.script = script; }

        @Override
        public void init(TrackInfo map) { }

        @Override
        public Controls decide(Observation obs) { return script.apply(obs); }
    }

    static void trackGeometry() {
        Check.equal(3, TrackLibrary.SUITE.size(), "suite size");
        for (Track t : TrackLibrary.suite()) {
            Check.that(t.length() > 800 && t.length() < 2000, t.id() + " length " + t.length());
            int n = t.sampleCount();
            double minSep = Double.MAX_VALUE, maxK = 0;
            for (int i = 0; i < n; i += 2) {
                maxK = Math.max(maxK, Math.abs(t.curvature(i)));
                for (int j = 0; j < n; j += 2) {
                    int d = Math.abs(i - j);
                    if (Math.min(d, n - d) < 90) continue;
                    minSep = Math.min(minSep, Math.hypot(t.x(i) - t.x(j), t.y(i) - t.y(j)));
                }
            }
            // Different parts of the track must be further apart than wall-to-wall width.
            Check.that(minSep > 2 * t.wallDistance() + 4, t.id() + " sections too close: " + minSep);
            Check.that(1 / maxK > 9, t.id() + " bend too tight: radius " + 1 / maxK);
            Track.Projection p = t.project(t.x(10), t.y(10));
            Check.that(Math.abs(p.offset()) < 1e-6 && Math.abs(p.s() - 10 * t.length() / n) < 0.05, "projection of a centerline sample");
        }
    }

    private static List<Race.Entrant> field() {
        return List.of(new Race.Entrant("A", new RacingLineDriver()), new Race.Entrant("B", new CenterlineDriver()),
                new Race.Entrant("C", new RacingLineDriver()),
                new Race.Entrant("D", new ScriptDriver(o -> new Controls(1, 0, Math.sin(o.tick() * 0.05) * 0.4, o.tick() % 200 < 50 ? 1 : 0))));
    }

    private static List<Long> hashes(long seed, int ticks) {
        Race race = new Race(TrackLibrary.load("pine-esses"), RaceConfig.game(2, seed), field());
        List<Long> out = new ArrayList<>();
        for (int i = 0; i < ticks && !race.isOver(); i++) {
            race.stepRace();
            out.add(race.stateHash());
        }
        return out;
    }

    static void determinism() {
        List<Long> a = hashes(7, 4000), b = hashes(7, 4000);
        Check.equal(a.size(), b.size(), "run lengths");
        for (int i = 0; i < a.size(); i++) Check.equal(a.get(i), b.get(i), "state hash at tick " + (i + 1));
        List<Long> c = hashes(8, 400);
        boolean differs = false;
        for (int i = 0; i < c.size(); i++) differs |= !c.get(i).equals(a.get(i));
        Check.that(differs, "a different seed should change the starting grid");
    }

    /** Feeds the game's race screen very different frame timings; per-tick state must match. */
    static void frameRateIndependence() {
        Map<Integer, Long> steady = runScreen(new double[]{1.0 / 30});
        Map<Integer, Long> jittery = runScreen(new double[]{0.004, 0.031, 0.017, 0.0069, 0.052});
        int common = 0;
        for (Map.Entry<Integer, Long> e : steady.entrySet()) {
            Long other = jittery.get(e.getKey());
            if (other == null) continue;
            common++;
            Check.equal(e.getValue(), other, "state at tick " + e.getKey());
        }
        Check.that(common > 100, "too few common ticks to compare: " + common);
    }

    private static Map<Integer, Long> runScreen(double[] frames) {
        GameApp app = new GameApp(DriverRegistry.baselines());
        GameApp.RaceSetup setup = new GameApp.RaceSetup("harbor-loop", DriverRegistry.baselines(), 3);
        RaceScreen screen = new RaceScreen(app, setup, new RacingLineDriver(), "Auto");
        app.setScreen(screen);
        Map<Integer, Long> seen = new LinkedHashMap<>();
        for (int f = 0; screen.race().tick() < 1500; f++) {
            screen.update(frames[f % frames.length]);
            seen.put(screen.race().tick(), screen.race().stateHash());
        }
        return seen;
    }

    static void observationLayout() {
        Check.equal(Observation.SIZE, Observation.OTHERS + Observation.MAX_OTHERS * Observation.OTHER_FIELDS, "layout size");
        final Observation[] seen = new Observation[1];
        Race race = new Race(TrackLibrary.load("harbor-loop"), RaceConfig.game(1, 1), List.of(
                new Race.Entrant("probe", new ScriptDriver(o -> { seen[0] = o; return Controls.COAST; })),
                new Race.Entrant("other", new CenterlineDriver())));
        race.stepRace();
        Observation o = seen[0];
        Check.equal(Observation.SIZE, o.toArray().length, "vector length");
        Check.that(!o.started() && o.countdownTicks() == Race.COUNTDOWN_TICKS, "countdown visible");
        Check.equal(1, o.otherCount(), "one other car");
        Check.that(Math.abs(o.otherY(0)) > 4 && Math.abs(o.otherY(0)) < 8, "other car is beside us on the grid: " + o.otherY(0));
        for (int i = 0; i < Observation.RAY_COUNT; i++) Check.that(o.ray(i) > 0 && o.ray(i) <= Observation.RAY_MAX, "ray " + i);
        Check.that(o.ray(4) > 60, "straight ahead on the start straight should be open: " + o.ray(4));
        Check.that(Math.abs(o.ray(0) + o.ray(8) - 14) < 1.5, "side rays span the 14 m road: " + (o.ray(0) + o.ray(8)));
        for (int i = 1; i < Observation.AHEAD_COUNT; i++) Check.that(o.aheadX(i) > o.aheadX(i - 1) - 25, "road ahead ordering");
        Check.that(Math.abs(o.aheadX(0) - 5) < 1.5, "first road-ahead point is ~5 m ahead: " + o.aheadX(0));
        Check.that(o.onRoad() && Math.abs(o.headingError()) < 0.05, "start pose on road and aligned");
    }

    static void oneTickDelay() {
        Race race = new Race(TrackLibrary.load("harbor-loop"), RaceConfig.game(1, 1), List.of(
                new Race.Entrant("late", new ScriptDriver(o -> new Controls(o.tick() >= 185 ? 1 : 0, 0, 0)))));
        Car car = race.cars().get(0);
        double x0 = car.x(), y0 = car.y();
        for (int i = 0; i < 186; i++) race.stepRace();   // ticks 0..185 done
        Check.that(car.x() == x0 && car.y() == y0 && car.speed() == 0, "throttle decided at tick 185 must not act on tick 185");
        race.stepRace();                                   // tick 186 applies it
        Check.that(car.speed() > 0, "throttle acts one tick later");

        Race eager = new Race(TrackLibrary.load("harbor-loop"), RaceConfig.game(1, 1), List.of(
                new Race.Entrant("eager", new ScriptDriver(o -> new Controls(1, 0, 0.5, 1)))));
        Car c2 = eager.cars().get(0);
        double ex = c2.x();
        for (int i = 0; i < Race.COUNTDOWN_TICKS; i++) eager.stepRace();
        Check.that(c2.x() == ex && c2.speed() == 0, "controls are ignored during the countdown");
        eager.stepRace();
        Check.that(c2.speed() > 0, "the decision from the last countdown tick applies at the green light");
    }

    private static Car runWith(Function<Observation, Controls> script, int ticks) {
        Race race = new Race(TrackLibrary.load("harbor-loop"), RaceConfig.gym(1, 1), List.of(new Race.Entrant("x", new ScriptDriver(script))));
        for (int i = 0; i < ticks && !race.isOver(); i++) race.stepRace();
        return race.cars().get(0);
    }

    static void contractDisqualification() {
        Car nan = runWith(o -> new Controls(1, 0, o.tick() > 200 ? Double.NaN : 0), 400);
        Check.equal(Car.Status.DISQUALIFIED, nan.status(), "NaN steering");
        Check.that(nan.statusReason().contains("steering") && nan.statusReason().contains("tick 201"), nan.statusReason());

        Car over = runWith(o -> new Controls(1.0000001, 0, 0), 10);
        Check.equal(Car.Status.DISQUALIFIED, over.status(), "throttle slightly above 1 is not clipped");
        Check.that(over.statusReason().contains("throttle"), over.statusReason());

        Car inf = runWith(o -> new Controls(1, 0, 0, Double.POSITIVE_INFINITY), 10);
        Check.equal(Car.Status.DISQUALIFIED, inf.status(), "infinite boost");

        Car negBrake = runWith(o -> new Controls(1, -0.1, 0), 10);
        Check.equal(Car.Status.DISQUALIFIED, negBrake.status(), "negative brake");

        Car nul = runWith(o -> null, 10);
        Check.that(nul.status() == Car.Status.DISQUALIFIED && nul.statusReason().contains("null"), "null controls");

        Car thrower = runWith(o -> { throw new IllegalStateException("boom"); }, 10);
        Check.that(thrower.status() == Car.Status.DISQUALIFIED && thrower.statusReason().contains("boom"), "exception");

        Car edges = runWith(o -> new Controls(1, 0, -1, 1), 600);
        Check.that(edges.status() != Car.Status.DISQUALIFIED, "exact range limits are legal: " + edges.statusReason());
        Check.that(edges.speed() > 0 || edges.wallHits() > 0, "the legal driver moved");

        Car initFail = new Race(TrackLibrary.load("harbor-loop"), RaceConfig.gym(1, 1), List.of(new Race.Entrant("i", new Driver() {
            @Override
            public void init(TrackInfo map) { throw new IllegalArgumentException("bad init"); }

            @Override
            public Controls decide(Observation obs) { return Controls.COAST; }
        }))).cars().get(0);
        Check.that(initFail.status() == Car.Status.DISQUALIFIED && initFail.statusReason().contains("bad init"), "init exception");
    }

    static void timeBudget() {
        Car slow = runWith(o -> {
            if (o.tick() == 150) {
                long until = System.nanoTime() + 70_000_000L;
                while (System.nanoTime() < until) Thread.onSpinWait();
            }
            return new Controls(0.5, 0, 0);
        }, 300);
        Check.equal(Car.Status.DISQUALIFIED, slow.status(), "70 ms decision");
        Check.that(slow.statusReason().contains("decision took"), slow.statusReason());
    }

    static void lapGates() {
        Track t = TrackLibrary.load("harbor-loop");
        double len = t.length();
        // A clean lap along the centerline: start 10 m behind the line, finish 5 m past it a lap later.
        LapTracker clean = new LapTracker(t);
        int laps = drive(clean, t, len - 10, 2 * len + 5, 1);
        Check.equal(1, laps, "one clean lap");
        Check.equal(1, clean.completedLaps(), "completed laps");
        Check.equal(Track.GATE_COUNT, clean.sectorTicks().size(), "12 sector times per lap");

        // Shortcut: after gate 2, jump to just before the line, skipping gates 3..11.
        LapTracker cheat = new LapTracker(t);
        drive(cheat, t, len - 10, len + t.gateS(2) + 4, 1);
        Check.equal(3, cheat.nextGate(), "next gate before the jump");
        Track.Sample from = t.sample(t.gateS(2) + 4), to = t.sample(len - 5);
        cheat.update(from.x(), from.y(), to.x(), to.y(), 9999);
        laps = drive(cheat, t, len - 5, len + 20, 10000);
        Check.equal(0, laps, "skipping gates must not count a lap");
        Check.equal(3, cheat.nextGate(), "still waiting for gate 3");
        Check.that(cheat.raceDistance(t.wrap(len + 20)) <= t.gateS(3) + 1e-9, "no race distance gained from the shortcut");

        // Rocking back and forth over the line never counts.
        LapTracker rock = new LapTracker(t);
        drive(rock, t, len - 10, len + 5, 1);
        for (int k = 0; k < 5; k++) {
            drive(rock, t, len + 5, len - 5, 100 + k * 40);
            drive(rock, t, len - 5, len + 5, 120 + k * 40);
        }
        Check.equal(1, rock.nextGate(), "only the first crossing counted");
        Check.equal(0, rock.completedLaps(), "crossing the line repeatedly");

        // Driving the whole lap backwards never counts.
        LapTracker backwards = new LapTracker(t);
        Check.equal(0, drive(backwards, t, len + 10, -len - 10, 1), "backwards laps");
    }

    /** Moves along the centerline from s0 to s1 in 1 m steps, returning laps completed. */
    private static int drive(LapTracker lt, Track t, double s0, double s1, int tick) {
        int laps = 0;
        double step = s1 > s0 ? 1 : -1;
        Track.Sample prev = t.sample(s0);
        for (double s = s0 + step; step > 0 ? s <= s1 : s >= s1; s += step) {
            Track.Sample cur = t.sample(s);
            if (lt.update(prev.x(), prev.y(), cur.x(), cur.y(), tick++)) laps++;
            prev = cur;
        }
        return laps;
    }

    static void baselinesFinish() {
        for (Track t : TrackLibrary.suite()) {
            double[] mean = new double[2];
            for (int d = 0; d < 2; d++) {
                Driver driver = d == 0 ? new RacingLineDriver() : new CenterlineDriver();
                Race race = new Race(t, RaceConfig.gym(3, 1), List.of(new Race.Entrant("d" + d, driver)));
                while (!race.isOver()) race.stepRace();
                Car c = race.cars().get(0);
                Check.equal(Car.Status.FINISHED, c.status(), t.id() + " driver " + d + " " + c.statusReason());
                Check.equal(3, c.laps().lapTicks().size(), "three laps");
                for (double lap : c.laps().lapTicks()) {
                    double s = lap / Race.TICKS_PER_SECOND;
                    Check.that(s > 15 && s < 60, t.id() + " lap time " + s);
                    mean[d] += s / 3;
                }
                Check.equal(0, c.wallHits(), t.id() + " baseline " + d + " wall hits");
            }
            Check.that(mean[0] < mean[1] - 2, t.id() + ": racing line should beat the centerline: " + mean[0] + " vs " + mean[1]);
            System.out.printf(java.util.Locale.ROOT, "      %-16s racing-line %.2f s/lap, centerline %.2f s/lap%n", t.id(), mean[0], mean[1]);
        }
    }

    /** A car that has finished must rank above every car still running (the old enum-order bug). */
    static void finishedBeatsRunning() {
        Race race = new Race(TrackLibrary.load("harbor-loop"), RaceConfig.game(2, 1), List.of(
                new Race.Entrant("slow", new CenterlineDriver()), new Race.Entrant("fast", new RacingLineDriver())));
        Car slow = race.cars().get(0), fast = race.cars().get(1);
        while (!race.isOver() && fast.status() != Car.Status.FINISHED) race.stepRace();
        Check.equal(Car.Status.FINISHED, fast.status(), "the racing line finishes first");
        Check.equal(Car.Status.RUNNING, slow.status(), "the centerline car is still running");
        Check.that(race.standings().get(0) == fast, "finished car is P1, not the running car");
        Check.that(race.standings().get(1) == slow, "running car is P2");
    }
}
