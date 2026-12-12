package botracing;

import botracing.game.SpectatorTests;
import botracing.train.TrainTests;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Runs every headless verification and exits non-zero if any fails.
 * Pass test-name fragments as arguments to run a subset, e.g. {@code ./test.sh gate}.
 */
public final class AllTests {
    private AllTests() {}

    /** A named check. */
    private record Test(String name, ThrowingRunnable body) {}

    /** A test body that may throw anything. */
    interface ThrowingRunnable {
        void run() throws Exception;
    }

    public static void main(String[] args) {
        List<Test> tests = List.of(
                new Test("tracks: geometry is sane and resource files load", SimTests::trackGeometry),
                new Test("determinism: same inputs twice give identical per-tick state", SimTests::determinism),
                new Test("determinism: frame rate never changes the race", SimTests::frameRateIndependence),
                new Test("contract: observation layout and sensors", SimTests::observationLayout),
                new Test("contract: decisions apply one tick later, countdown ignored", SimTests::oneTickDelay),
                new Test("contract: NaN / out-of-range / null / exception disqualify, no clipping", SimTests::contractDisqualification),
                new Test("contract: time budget disqualifies a slow driver", SimTests::timeBudget),
                new Test("laps: ordered gates count laps and reject shortcuts", SimTests::lapGates),
                new Test("baselines: both finish 3 laps on every track", SimTests::baselinesFinish),
                new Test("standings: a finished car always ranks above a running one", SimTests::finishedBeatsRunning),
                new Test("gym: solo and race output with telemetry files", GymTests::gymOutput),
                new Test("gate: accepts both baselines", GymTests::gateAcceptsBaselines),
                new Test("gate: rejects broken, NaN, non-deterministic, forbidden and static-state drivers", GymTests::gateRejectsBadDrivers),
                new Test("train: mock model end to end keeps the best validated version", TrainTests::mockTrainingLoop),
                new Test("train: API key never leaks; Responses JSON parsing", TrainTests::keySafetyAndParsing),
                new Test("ui: render title, setup, race and results to build/ui", UiTests::renderScreens),
                new Test("ui: live standings include model and driving style", UiTests::driverLabels),
                new Test("ui: full grid, selection limit, rival sensors and results", UiTests::fullGrid),
                new Test("telemetry: real observations and next-tick commands", SpectatorTests::telemetry),
                new Test("telemetry: road samples and rival brackets follow the camera", SpectatorTests::sensorMarkers),
                new Test("spectate: park the player, follow each rival, and return to driving", SpectatorTests::followIndividualRivals));
        List<String> failures = new ArrayList<>();
        int run = 0;
        for (Test t : tests) {
            if (!selected(t.name(), args)) continue;
            run++;
            long start = System.nanoTime();
            try {
                t.body().run();
                System.out.printf(Locale.ROOT, "PASS  %-82s %6.1f s%n", t.name(), (System.nanoTime() - start) / 1e9);
            } catch (Throwable e) {
                System.out.printf(Locale.ROOT, "FAIL  %s%n      %s%n", t.name(), e);
                for (StackTraceElement el : e.getStackTrace()) {
                    if (el.getClassName().startsWith("botracing")) System.out.println("        at " + el);
                }
                failures.add(t.name());
            }
        }
        System.out.println();
        System.out.println((run - failures.size()) + "/" + run + " checks passed");
        if (!failures.isEmpty()) System.exit(1);
    }

    private static boolean selected(String name, String[] args) {
        if (args.length == 0) return true;
        for (String a : args) if (name.contains(a)) return true;
        return false;
    }
}
