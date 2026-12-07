package botracing.gym;

import botracing.drivers.DriverEntry;
import botracing.sim.Car;
import botracing.sim.Race;
import botracing.sim.RaceConfig;
import botracing.sim.Track;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicReference;

public final class GymRunner {

    public static final long WATCHDOG_MILLIS = 120_000;

    private GymRunner() {}

    public record Run(String trackId, long seed, int laps, List<RunResult> results, Telemetry telemetry,
                      List<String> events, int ticks, String failure) {

        public RunResult subject() { return results.get(0); }

        public boolean failed() { return failure != null; }

        public List<RunResult> byPosition() {
            List<RunResult> sorted = new ArrayList<>(results);
            sorted.sort((a, b) -> Integer.compare(a.position(), b.position()));
            return sorted;
        }
    }

    public static Run solo(DriverEntry entry, Track track, long seed, int laps) {
        return race(List.of(entry), track, RaceConfig.gym(laps, seed), WATCHDOG_MILLIS);
    }

    public static Run race(List<DriverEntry> entries, Track track, long seed, int laps) {
        return race(entries, track, RaceConfig.gym(laps, seed), WATCHDOG_MILLIS);
    }

    public static Run race(List<DriverEntry> entries, Track track, RaceConfig config, long watchdogMillis) {
        AtomicReference<Run> result = new AtomicReference<>();
        AtomicReference<Throwable> crash = new AtomicReference<>();
        Thread worker = new Thread(() -> {
            try {
                result.set(runOnThisThread(entries, track, config));
            } catch (Throwable t) {
                crash.set(t);
            }
        }, "gym-run");
        worker.setDaemon(true);
        worker.start();
        try {
            worker.join(watchdogMillis);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        if (worker.isAlive()) {
            stop(worker);
            return failedRun(entries, track, config, "watchdog: run exceeded " + watchdogMillis / 1000
                    + " s of real time (a driver may be stuck in a loop)");
        }
        if (crash.get() != null) {
            return failedRun(entries, track, config, "harness error: " + crash.get());
        }
        return result.get();
    }

    static Run runOnThisThread(List<DriverEntry> entries, Track track, RaceConfig config) {
        List<Race.Entrant> entrants = new ArrayList<>();
        List<String> creationProblems = new ArrayList<>();
        for (DriverEntry e : entries) {
            botracing.api.Driver d;
            try {
                d = e.create();
            } catch (RuntimeException | LinkageError ex) {
                creationProblems.add(e.displayName() + ": constructor failed: " + ex);
                d = null;
            }
            entrants.add(new Race.Entrant(e.displayName(), d == null ? new ThrowingDriver(ex(creationProblems)) : d));
        }
        Race race = new Race(track, config, entrants);
        Telemetry telemetry = new Telemetry();
        while (!race.isOver()) {
            race.stepRace();
            telemetry.record(race);
        }
        List<RunResult> results = new ArrayList<>();
        for (Car c : race.cars()) results.add(RunResult.of(race, c));
        return new Run(track.id(), config.seed(), config.laps(), results, telemetry, List.copyOf(race.events()), race.tick(), null);
    }

    private static String ex(List<String> problems) {
        return problems.get(problems.size() - 1);
    }

    private static Run failedRun(List<DriverEntry> entries, Track track, RaceConfig config, String why) {
        List<RunResult> results = new ArrayList<>();
        for (int i = 0; i < entries.size(); i++) {
            results.add(new RunResult(entries.get(i).displayName(), "DISQUALIFIED", why, i + 1, List.of(), List.of(),
                    Double.NaN, 0, 0, 0, 0, 0, 0, 0, 0));
        }
        return new Run(track.id(), config.seed(), config.laps(), results, new Telemetry(), List.of(why), 0, why);
    }

    @SuppressWarnings({"deprecation", "removal"})
    static void stop(Thread t) {
        try {
            t.stop();
        } catch (UnsupportedOperationException ignored) {

        }
    }

    private static final class ThrowingDriver implements botracing.api.Driver {
        private final String message;

        ThrowingDriver(String message) { this.message = message; }

        @Override
        public void init(botracing.api.TrackInfo map) { throw new IllegalStateException(message); }

        @Override
        public botracing.api.Controls decide(botracing.api.Observation obs) { throw new IllegalStateException(message); }
    }
}
