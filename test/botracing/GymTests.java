package botracing;

import botracing.drivers.DriverEntry;
import botracing.drivers.DriverRegistry;
import botracing.gym.Gym;
import botracing.gym.ValidationGate;
import botracing.sandbox.DriverCompiler;
import botracing.train.MockModelClient;
import botracing.train.MockModelClient.Canned;

import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

/** Gym CLI output and the validation gate. */
final class GymTests {
    private GymTests() {}

    static Path tempDir(String name) throws Exception {
        Path dir = Path.of(System.getProperty("java.io.tmpdir"), "bot-racing-tests", name);
        if (Files.exists(dir)) {
            try (var walk = Files.walk(dir)) {
                for (Path p : (Iterable<Path>) walk.sorted((a, b) -> b.compareTo(a))::iterator) Files.delete(p);
            }
        }
        Files.createDirectories(dir);
        return dir;
    }

    static void gymOutput() throws Exception {
        Path out = tempDir("gym");
        Gym.main(new String[]{"solo", "centerline", "--tracks", "harbor-loop,quarry-hairpins", "--seeds", "1,2", "--out", out.toString()});
        Path csv = out.resolve("solo-centerline/harbor-loop-seed1.csv");
        Check.that(Files.isRegularFile(csv), "telemetry CSV written");
        List<String> rows = Files.readAllLines(csv, StandardCharsets.UTF_8);
        Check.equal("tick,car,x,y,heading,speed,s,offset,lap,gate,on_road,throttle,brake,steering,boost", rows.get(0), "CSV header");
        Check.that(rows.size() > 100, "enough telemetry rows: " + rows.size());
        Check.equal(15, rows.get(5).split(",").length, "CSV columns");
        String events = Files.readString(out.resolve("solo-centerline/quarry-hairpins-seed2.events.txt"), StandardCharsets.UTF_8);
        Check.that(events.contains("FINISHED") && events.contains("lap 1") && events.contains("off-road"), "event log has results and laps");

        Gym.main(new String[]{"race", "racing-line,centerline,racing-line", "--laps", "1", "--seed", "3", "--out", out.toString()});
        List<String> race = Files.readAllLines(out.resolve("race-harbor-loop-seed3/race.csv"), StandardCharsets.UTF_8);
        boolean car2 = race.stream().anyMatch(r -> r.split(",")[1].equals("2"));
        Check.that(car2, "race telemetry includes every car");
        String raceEvents = Files.readString(out.resolve("race-harbor-loop-seed3/race.events.txt"), StandardCharsets.UTF_8);
        Check.that(raceEvents.contains("P1 ") && raceEvents.contains("P3 ") && raceEvents.contains("contacts"), "race results listed");
    }

    static void gateAcceptsBaselines() {
        for (DriverEntry e : DriverRegistry.baselines()) {
            ValidationGate.Report r = ValidationGate.validate(e);
            Check.that(r.passed(), e.id() + " should pass:\n" + r.text());
            Check.equal(6, r.suite().size(), "suite runs");
            Check.equal(6, r.finishedRuns(), "finished runs");
            Check.that(r.warnings().isEmpty(), "no warnings: " + r.warnings());
        }
    }

    static void gateRejectsBadDrivers() throws Exception {
        Path dir = tempDir("gate");
        DriverCompiler.Result broken = compile(Canned.BROKEN, dir);
        Check.that(!broken.ok() && broken.problems().get(0).contains("compile error"), "broken: " + broken.problems());

        DriverCompiler.Result forbidden = compile(Canned.FORBIDDEN, dir);
        Check.that(!forbidden.ok() && String.join(" ", forbidden.problems()).contains("System"), "forbidden: " + forbidden.problems());

        DriverCompiler.Result statics = compile(Canned.STATIC_STATE, dir);
        Check.that(!statics.ok() && String.join(" ", statics.problems()).contains("static mutable field"), "static: " + statics.problems());

        DriverCompiler.Result nan = compile(Canned.NAN, dir);
        Check.that(nan.ok(), "NaN driver compiles: " + nan.problems());
        ValidationGate.Report nanReport = ValidationGate.validate(entry("nan", nan));
        Check.that(!nanReport.passed() && String.join(" ", nanReport.problems()).contains("steering NaN"), "NaN rejected:\n" + nanReport.text());

        DriverCompiler.Result random = compile(Canned.NONDETERMINISTIC, dir);
        Check.that(random.ok(), "non-deterministic driver passes the static scans (only replay can catch it): " + random.problems());
        ValidationGate.Report randomReport = ValidationGate.validate(entry("random", random));
        Check.that(!randomReport.passed() && String.join(" ", randomReport.problems()).contains("replay mismatch"),
                "non-determinism rejected:\n" + randomReport.text());

        DriverCompiler.Result good = compile(Canned.VALID_FAST, dir);
        ValidationGate.Report goodReport = ValidationGate.validate(entry("good", good));
        Check.that(goodReport.passed(), "valid mock driver passes:\n" + goodReport.text());

        // Extra source-scan cases a model might try.
        String reflect = MockModelClient.source(Canned.VALID_SLOW).replace("__CLASS__", "Sneaky")
                .replace("public void init(TrackInfo map) { }", "public void init(TrackInfo map) { Object o = getClass(); }");
        Check.that(!DriverCompiler.compile(reflect, "Sneaky", dir.resolve("sneaky")).ok(), "reflection rejected");
        String io = "import java.io.File;\n" + MockModelClient.source(Canned.VALID_SLOW).replace("__CLASS__", "Writer");
        Check.that(!DriverCompiler.compile(io, "Writer", dir.resolve("writer")).ok(), "java.io import rejected");
        String wrongName = MockModelClient.source(Canned.VALID_SLOW).replace("__CLASS__", "Other");
        Check.that(!DriverCompiler.compile(wrongName, "Expected", dir.resolve("name")).ok(), "wrong class name rejected");
    }

    private static DriverCompiler.Result compile(Canned which, Path dir) {
        String name = "Mock" + which.name().replace("_", "");
        return DriverCompiler.compile(MockModelClient.source(which).replace("__CLASS__", name), name, dir.resolve(name));
    }

    private static DriverEntry entry(String id, DriverCompiler.Result compiled) {
        return new DriverEntry(id, id, "test", DriverEntry.Kind.CUSTOM, compiled::newInstance);
    }
}
