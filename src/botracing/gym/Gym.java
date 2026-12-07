package botracing.gym;

import botracing.drivers.DriverEntry;
import botracing.drivers.DriverRegistry;
import botracing.sandbox.DriverCompiler;
import botracing.sandbox.SourceScanner;
import botracing.sim.Track;
import botracing.sim.TrackLibrary;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public final class Gym {
    private Gym() {}

    public static void main(String[] args) throws IOException {
        if (args.length == 0 || args[0].equals("help") || args[0].equals("--help")) {
            usage();
            return;
        }
        Options o = Options.parse(args);
        switch (args[0]) {
            case "list" -> list();
            case "solo" -> solo(o);
            case "race" -> race(o);
            case "validate" -> validate(o);
            default -> {
                System.err.println("Unknown command: " + args[0]);
                usage();
                System.exit(2);
            }
        }
    }

    private static void usage() {
        System.out.println("""
                Bot Racing gym (headless, deterministic, 60 ticks/s)

                  ./gym.sh list                         drivers you can use
                  ./gym.sh solo DRIVER [options]        solo suite: every track x seeds
                  ./gym.sh race D1,D2,... [options]     bot-vs-bot race
                  ./gym.sh validate DRIVER              the validation gate used by training

                DRIVER is an id from 'list' or a path to a .java file implementing Driver.
                Options: --laps N  --tracks all|id,id  --seeds 1,2  --track ID  --seed N  --out DIR
                Output: lap times, DNFs, off-road time, contacts, plus CSV telemetry in build/gym/.
                """);
    }

    private static void list() {
        System.out.println("Drivers:");
        for (DriverEntry e : DriverRegistry.all()) {
            System.out.printf(Locale.ROOT, "  %-14s %-34s %s%n", e.id(), e.displayName(), e.description());
        }
        System.out.println("Tracks: " + TrackLibrary.SUITE);
    }

    private static void solo(Options o) throws IOException {
        DriverEntry entry = resolve(o.subject);
        List<Track> tracks = o.tracks;
        System.out.printf(Locale.ROOT, "Solo suite for %s: %d track(s) x seeds %s, %d lap(s), lap limit 7200 ticks%n",
                entry.displayName(), tracks.size(), o.seedsText(), o.laps);
        Path out = o.out.resolve("solo-" + safe(entry.id()));
        double total = 0;
        int finished = 0, runs = 0;
        for (Track track : tracks) {
            for (long seed : o.seeds) {
                GymRunner.Run run = GymRunner.solo(entry, track, seed, o.laps);
                RunResult r = run.subject();
                runs++;
                if (r.finished()) { finished++; total += r.totalTime(); }
                System.out.printf(Locale.ROOT, "  %-16s seed %d  %s%n", track.id(), seed, r.summaryLine());
                run.telemetry().write(out, track.id() + "-seed" + seed, run.events(), run.results());
            }
        }
        System.out.printf(Locale.ROOT, "Finished %d/%d runs%s. Telemetry: %s%n", finished, runs,
                finished == runs ? String.format(Locale.ROOT, ", mean race time %.3f s", total / runs) : "", out);
    }

    private static void race(Options o) throws IOException {
        List<DriverEntry> field = new ArrayList<>();
        for (String id : o.subject.split(",")) field.add(resolve(id.trim()));
        Track track = o.track;
        GymRunner.Run run = GymRunner.race(field, track, o.seed, o.laps);
        System.out.printf(Locale.ROOT, "Race on %s, %d laps, seed %d (%d ticks):%n", track.name(), o.laps, o.seed, run.ticks());
        for (RunResult r : run.byPosition()) System.out.println("  " + r.summaryLine());
        Path out = o.out.resolve("race-" + track.id() + "-seed" + o.seed);
        run.telemetry().write(out, "race", run.events(), run.results());
        System.out.println("Telemetry: " + out);
    }

    private static void validate(Options o) {
        DriverEntry entry = resolve(o.subject);
        ValidationGate.Report report = ValidationGate.validate(entry);
        System.out.print(report.text());
        if (!report.passed()) System.exit(1);
    }

    static DriverEntry resolve(String spec) {
        if (spec.endsWith(".java")) {
            try {
                Path file = Path.of(spec);
                String source = Files.readString(file, StandardCharsets.UTF_8);
                String name = SourceScanner.className(source);
                if (name == null) throw new IllegalArgumentException("No public class in " + spec);
                DriverCompiler.Result compiled = DriverCompiler.compile(source, name,
                        DriverRegistry.home().resolve("build/gym/custom/" + name));
                if (!compiled.ok()) {
                    System.err.println(spec + " was rejected before racing:");
                    for (String p : compiled.problems()) System.err.println("  " + p);
                    System.exit(1);
                }
                return new DriverEntry(name, name, "custom driver from " + spec, DriverEntry.Kind.CUSTOM, compiled::newInstance);
            } catch (IOException e) {
                throw new IllegalArgumentException("Cannot read " + spec + ": " + e.getMessage());
            }
        }
        DriverEntry e = DriverRegistry.find(spec);
        if (e == null) {
            System.err.println("Unknown driver '" + spec + "'. Run ./gym.sh list");
            System.exit(2);
        }
        return e;
    }

    private static String safe(String s) {
        return s.replaceAll("[^A-Za-z0-9_-]", "_");
    }

    private static final class Options {
        String subject = "";
        int laps = -1;
        List<Track> tracks = TrackLibrary.suite();
        long[] seeds = ValidationGate.SEEDS.clone();
        Track track = TrackLibrary.load(TrackLibrary.SUITE.get(0));
        long seed = 1;
        Path out = DriverRegistry.home().resolve("build/gym");

        static Options parse(String[] args) {
            Options o = new Options();
            if (args.length > 1) o.subject = args[1];
            for (int i = 2; i < args.length; i++) {
                String value = i + 1 < args.length ? args[i + 1] : "";
                switch (args[i]) {
                    case "--laps" -> { o.laps = Integer.parseInt(value); i++; }
                    case "--seed" -> { o.seed = Long.parseLong(value); i++; }
                    case "--track" -> { o.track = TrackLibrary.load(value); i++; }
                    case "--out" -> { o.out = Path.of(value); i++; }
                    case "--seeds" -> {
                        String[] parts = value.split(",");
                        o.seeds = new long[parts.length];
                        for (int k = 0; k < parts.length; k++) o.seeds[k] = Long.parseLong(parts[k].trim());
                        i++;
                    }
                    case "--tracks" -> {
                        if (!value.equals("all")) {
                            o.tracks = new ArrayList<>();
                            for (String id : value.split(",")) o.tracks.add(TrackLibrary.load(id.trim()));
                        }
                        i++;
                    }
                    default -> throw new IllegalArgumentException("Unknown option " + args[i]);
                }
            }
            if (o.laps < 0) o.laps = args[0].equals("race") ? 3 : 1;
            return o;
        }

        String seedsText() {
            StringBuilder sb = new StringBuilder();
            for (long s : seeds) sb.append(sb.length() == 0 ? "" : ",").append(s);
            return sb.toString();
        }
    }
}
