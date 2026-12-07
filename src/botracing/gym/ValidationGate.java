package botracing.gym;

import botracing.drivers.DriverEntry;
import botracing.drivers.DriverRegistry;
import botracing.sim.Car;
import botracing.sim.Race;
import botracing.sim.RaceConfig;
import botracing.sim.Track;
import botracing.sim.TrackLibrary;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public final class ValidationGate {

    public static final long[] SEEDS = {1, 2};

    public static final int SUITE_LAPS = 1;

    public static final int STARTUP_TICKS = 120;

    private ValidationGate() {}

    public record Report(String driver, boolean passed, List<String> problems, List<String> warnings,
                         List<GymRunner.Run> suite, GymRunner.Run race) {

        public double meanLapTime() {
            if (suite.isEmpty()) return Double.POSITIVE_INFINITY;
            double sum = 0;
            for (GymRunner.Run r : suite) {
                if (!r.subject().finished()) return Double.POSITIVE_INFINITY;
                sum += r.subject().totalTime();
            }
            return sum / suite.size();
        }

        public int finishedRuns() {
            int n = 0;
            for (GymRunner.Run r : suite) if (r.subject().finished()) n++;
            return n;
        }

        public String text() {
            StringBuilder sb = new StringBuilder();
            sb.append("Validation of ").append(driver).append(": ").append(passed ? "PASSED" : "REJECTED").append('\n');
            for (String p : problems) sb.append("  problem: ").append(p).append('\n');
            for (String w : warnings) sb.append("  warning: ").append(w).append('\n');
            for (GymRunner.Run r : suite) {
                sb.append(String.format(Locale.ROOT, "  %-16s seed %d: ", r.trackId(), r.seed())).append(r.subject().summaryLine()).append('\n');
            }
            if (race != null) {
                sb.append("  race on ").append(race.trackId()).append(":\n");
                for (RunResult rr : race.byPosition()) sb.append("    ").append(rr.summaryLine()).append('\n');
            }
            return sb.toString();
        }
    }

    public static Report validate(DriverEntry entry) {
        List<String> problems = new ArrayList<>(), warnings = new ArrayList<>();
        List<Track> tracks = TrackLibrary.suite();

        for (Track track : tracks) {
            String startup = startupCheck(entry, track);
            if (startup != null) problems.add("start-up on " + track.id() + ": " + startup);
        }
        if (!problems.isEmpty()) return new Report(entry.displayName(), false, problems, warnings, List.of(), null);

        List<GymRunner.Run> suite = new ArrayList<>();
        for (Track track : tracks) {
            for (long seed : SEEDS) {
                GymRunner.Run run = GymRunner.solo(entry, track, seed, SUITE_LAPS);
                suite.add(run);
                RunResult r = run.subject();
                String where = track.id() + " seed " + seed;
                if (r.disqualified()) {
                    problems.add(where + ": disqualified - " + r.reason());
                    continue;
                }
                if (!r.finished()) warnings.add(where + ": did not finish (" + r.reason() + ")");
                GymRunner.Run replay = GymRunner.solo(entry, track, seed, SUITE_LAPS);
                String parity = compare(run.telemetry().hashes(), replay.telemetry().hashes());
                if (parity != null) problems.add(where + ": replay mismatch - " + parity);
            }
        }

        GymRunner.Run race = null;
        if (problems.isEmpty()) {
            List<DriverEntry> field = new ArrayList<>();
            field.add(entry);
            field.addAll(DriverRegistry.baselines());
            race = GymRunner.race(field, tracks.get(0), 1, 2);
            RunResult mine = race.results().get(0);
            if (mine.disqualified()) problems.add("race with other cars: disqualified - " + mine.reason());
        }
        return new Report(entry.displayName(), problems.isEmpty(), problems, warnings, suite, race);
    }

    private static String startupCheck(DriverEntry entry, Track track) {
        final String[] outcome = {null};
        Thread worker = new Thread(() -> {
            try {
                Race race = new Race(track, RaceConfig.gym(1, 1), List.of(new Race.Entrant(entry.displayName(), entry.create())));
                for (int i = 0; i < STARTUP_TICKS && !race.isOver(); i++) race.stepRace();
                Car car = race.cars().get(0);
                if (car.status() == Car.Status.DISQUALIFIED) outcome[0] = car.statusReason();
                else outcome[0] = "";
            } catch (Throwable t) {
                outcome[0] = "could not start: " + t;
            }
        }, "startup-check");
        worker.setDaemon(true);
        worker.start();
        try {
            worker.join(15_000);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        if (worker.isAlive()) GymRunner.stop(worker);
        if (outcome[0] == null) return "did not complete 120 ticks within 15 s";
        return outcome[0].isEmpty() ? null : outcome[0];
    }

    static String compare(List<Long> first, List<Long> second) {
        int n = Math.min(first.size(), second.size());
        for (int i = 0; i < n; i++) {
            if (!first.get(i).equals(second.get(i))) return "state differs at tick " + (i + 1);
        }
        if (first.size() != second.size()) return "runs have different lengths (" + first.size() + " vs " + second.size() + " ticks)";
        return null;
    }
}
