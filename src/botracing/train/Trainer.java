package botracing.train;

import botracing.drivers.DriverEntry;
import botracing.drivers.DriverRegistry;
import botracing.gym.Feedback;
import botracing.gym.ValidationGate;
import botracing.sandbox.DriverCompiler;

import java.io.IOException;
import java.io.Reader;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.DirectoryStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.nio.file.StandardOpenOption;
import java.time.LocalDateTime;
import java.time.format.DateTimeFormatter;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Properties;
import java.util.stream.Stream;

public final class Trainer {
    public static final String DEFAULT_MODEL = "gpt-6.2-sol";

    private final ModelClient client;
    private final Path driversDir;
    private final int traceRows;
    private ValidationGate.Report reference;
    private long inputTokens, outputTokens;
    private boolean fatal;

    public record PersonaSummary(Persona persona, int accepted, int rejected, double bestScore, int bestRound, boolean improved) {}

    public Trainer(ModelClient client, Path driversDir, int traceRows) {
        this.client = client;
        this.driversDir = driversDir;
        this.traceRows = traceRows;
    }

    public static void main(String[] args) {
        Options o;
        try {
            o = Options.parse(args);
        } catch (IllegalArgumentException e) {
            System.err.println(e.getMessage());
            System.err.println("Run ./train.sh --help");
            System.exit(2);
            return;
        }
        if (o.help) {
            usage();
            return;
        }
        ModelClient client;
        if (o.mock) {
            client = MockModelClient.demo();
        } else {
            try {
                ApiKey key = ApiKey.load(o.keyFile);
                System.out.println("API key: loaded from " + key.source() + " (never printed or stored)");
                client = new OpenAIResponsesClient(key, o.model, o.maxOutputTokens, o.reasoning);
            } catch (IllegalStateException e) {
                System.err.println(e.getMessage());
                System.exit(2);
                return;
            }
        }
        Trainer trainer = new Trainer(client, o.driversDir, o.traceRows);
        List<Persona> personas = o.tag == null ? o.personas : o.personas.stream().map(p -> p.tagged(o.tag)).toList();
        List<PersonaSummary> results = trainer.train(personas, o.rounds);
        boolean anyAccepted = results.stream().anyMatch(r -> Double.isFinite(r.bestScore()));
        System.exit(trainer.fatal ? 1 : (anyAccepted ? 0 : 3));
    }

    private static void usage() {
        System.out.println("""
                Bot Racing trainer: an OpenAI model writes the rival drivers.

                  OPENAI_API_KEY=... ./train.sh [options]
                  ./train.sh --key-file PATH [options]

                Options:
                  --rounds N            rounds per persona (default 3)
                  --personas K          train the first K personas (default 4)
                  --persona ID[,ID]     train specific personas: smooth, aggressive, defender, rookie
                  --model NAME          default gpt-6.2-sol
                  --tag LABEL           train separate copies of the personas, e.g. --tag astra-6
                  --max-output-tokens N default 24000
                  --reasoning LEVEL     low | medium | high (omitted by default)
                  --trace-rows N        telemetry rows sent back per round (default 40)
                  --drivers-dir DIR     default ./drivers
                  --mock                offline demo with a canned fake model (no key, no cost)

                Cheapest real run: ./train.sh --key-file PATH --rounds 2 --personas 1   (2 API calls)
                Each round = 1 API call. The key is read from the file or environment only, never printed or saved.
                """);
    }

    public List<PersonaSummary> train(List<Persona> personas, int rounds) {
        System.out.printf(Locale.ROOT, "Bot Racing trainer: model %s, %d round(s) x %d persona(s) = up to %d model call(s)%n",
                client.modelName(), rounds, personas.size(), rounds * personas.size());
        System.out.println("Drivers folder: " + driversDir);
        System.out.print("Reference: validating the racing-line baseline ... ");
        reference = ValidationGate.validate(DriverRegistry.baselines().get(0));
        System.out.printf(Locale.ROOT, "mean lap %.3f s%n", reference.meanLapTime());
        List<PersonaSummary> summaries = new ArrayList<>();
        for (Persona p : personas) {
            if (fatal) break;
            summaries.add(trainPersona(p, rounds));
        }
        System.out.println();
        System.out.println("Summary");
        System.out.println("  persona     class               accepted rejected  best score  best round");
        for (PersonaSummary s : summaries) {
            System.out.printf(Locale.ROOT, "  %-11s %-19s %8d %8d  %10s  %s%s%n", s.persona().id(), s.persona().className(),
                    s.accepted(), s.rejected(), Double.isFinite(s.bestScore()) ? String.format(Locale.ROOT, "%.3f", s.bestScore()) : "none",
                    s.bestRound() > 0 ? "round " + s.bestRound() : "-", s.improved() ? "  (improved this session)" : "");
        }
        if (inputTokens > 0 || outputTokens > 0) {
            System.out.printf(Locale.ROOT, "Tokens used: %,d input, %,d output%n", inputTokens, outputTokens);
        }
        System.out.println("Validated drivers appear automatically as rivals in ./run.sh.");
        return summaries;
    }

    private PersonaSummary trainPersona(Persona persona, int rounds) {
        Path dir = driversDir.resolve(persona.id());
        Path best = dir.resolve("best");
        System.out.println();
        System.out.println("=== " + persona.displayName() + " (" + persona.id() + ", class " + persona.className() + ") ===");
        double refMean = reference.meanLapTime();
        double bestScore = Double.POSITIVE_INFINITY;
        int bestRound = 0;
        String bestSource = null, bestFeedback = null;
        Properties meta = readMeta(best);
        if (meta != null && DriverRegistry.loadBest(best) != null) {
            bestScore = Double.parseDouble(meta.getProperty("score", "Infinity"));
            bestRound = Integer.parseInt(meta.getProperty("round", "0"));
            bestSource = read(best.resolve(persona.className() + ".java"));
            bestFeedback = read(best.resolve("report.txt"));
            System.out.printf(Locale.ROOT, "  continuing from best round %d (score %.3f)%n", bestRound, bestScore);
        }
        String lastSource = null, lastFeedback = null;
        int accepted = 0, rejected = 0;
        boolean improved = false;
        int firstRound = nextRoundNumber(dir.resolve("history"));
        for (int r = 0; r < rounds && !fatal; r++) {
            int roundNo = firstRound + r;
            Path roundDir = dir.resolve("history").resolve(String.format(Locale.ROOT, "round-%03d", roundNo));
            System.out.printf(Locale.ROOT, "[%s %d/%d] round %d%n", persona.id(), r + 1, rounds, roundNo);
            String input = PromptBuilder.input(persona, r + 1, rounds, refMean, bestSource, bestFeedback, lastSource, lastFeedback);
            write(roundDir.resolve("prompt.txt"), input);

            System.out.printf(Locale.ROOT, "  -> asking %s (prompt %,d chars) ... ", client.modelName(), input.length() + PromptBuilder.instructions().length());
            long start = System.nanoTime();
            ModelClient.Reply reply;
            try {
                reply = client.complete(PromptBuilder.instructions(), input);
            } catch (IOException e) {
                System.out.println("FAILED");
                System.out.println("     " + e.getMessage());
                log(dir, roundNo, "API error", e.getMessage(), Double.NaN);
                String msg = String.valueOf(e.getMessage());
                if (msg.startsWith("HTTP 4") && !msg.startsWith("HTTP 429")) {
                    System.out.println("     Stopping: this error will not go away by retrying (check the key, model name and account).");
                    fatal = true;
                }
                rejected++;
                continue;
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                fatal = true;
                break;
            }
            inputTokens += Math.max(0, reply.inputTokens());
            outputTokens += Math.max(0, reply.outputTokens());
            System.out.printf(Locale.ROOT, "done in %.1f s (%,d chars%s)%n", (System.nanoTime() - start) / 1e9, reply.text().length(),
                    reply.inputTokens() > 0 ? String.format(Locale.ROOT, ", %,d in / %,d out tokens", reply.inputTokens(), reply.outputTokens()) : "");
            write(roundDir.resolve("response.txt"), reply.text());

            String source = PromptBuilder.extractJava(reply.text());
            if (source == null) {
                lastSource = "(no code)";
                lastFeedback = "Your reply contained no ```java code block. Reply with the complete class in one java code block.";
                System.out.println("  -> no Java code in the reply: REJECTED");
                write(roundDir.resolve("report.txt"), lastFeedback);
                log(dir, roundNo, "rejected", "no code block", Double.NaN);
                rejected++;
                continue;
            }

            System.out.print("  -> compile + static checks ... ");
            DriverCompiler.Result compiled = DriverCompiler.compile(source, persona.className(), roundDir);
            if (!compiled.ok()) {
                System.out.println("REJECTED (" + compiled.problems().size() + " problem(s))");
                for (int i = 0; i < Math.min(3, compiled.problems().size()); i++) System.out.println("     " + compiled.problems().get(i));
                lastSource = source;
                lastFeedback = "Rejected before racing:\n- " + String.join("\n- ", compiled.problems());
                write(roundDir.resolve("report.txt"), lastFeedback);
                log(dir, roundNo, "rejected", compiled.problems().get(0), Double.NaN);
                rejected++;
                continue;
            }
            System.out.println("ok");

            System.out.print("  -> validation gate (start-up, 6 suite runs + replays, race) ... ");
            DriverEntry entry = new DriverEntry(persona.id(), persona.displayName(), persona.brief(), DriverEntry.Kind.TRAINED, compiled::newInstance);
            ValidationGate.Report report = ValidationGate.validate(entry);
            String feedback = Feedback.forModel(report, reference, traceRows);
            write(roundDir.resolve("report.txt"), feedback);
            if (!report.passed()) {
                System.out.println("REJECTED");
                for (int i = 0; i < Math.min(3, report.problems().size()); i++) System.out.println("     " + report.problems().get(i));
                lastSource = source;
                lastFeedback = feedback;
                log(dir, roundNo, "rejected", report.problems().get(0), Double.NaN);
                rejected++;
                continue;
            }
            accepted++;
            double mean = report.meanLapTime();
            double score = persona.score(mean, refMean);
            System.out.printf(Locale.ROOT, "PASSED (%d/%d runs finished)%n", report.finishedRuns(), report.suite().size());
            boolean better = score < bestScore;
            System.out.printf(Locale.ROOT, "  -> score %s (mean lap %s)%s%n", fmt(score), fmt(mean),
                    better ? "  * new best" + (Double.isFinite(bestScore) ? " (was " + fmt(bestScore) + ")" : "") : "  (best stays " + fmt(bestScore) + ")");
            if (better) {
                promote(persona, roundDir, best, roundNo, score, mean, source, feedback);
                bestScore = score;
                bestRound = roundNo;
                bestSource = source;
                bestFeedback = feedback;
                lastSource = null;
                lastFeedback = null;
                improved = true;
                log(dir, roundNo, "accepted, new best", "", score);
            } else {
                lastSource = source;
                lastFeedback = "Validated but not better than the best (score " + fmt(score) + " vs " + fmt(bestScore) + ").\n" + feedback;
                log(dir, roundNo, "accepted, not better", "", score);
            }
        }
        return new PersonaSummary(persona, accepted, rejected, bestScore, bestRound, improved);
    }

    private void promote(Persona persona, Path roundDir, Path best, int round, double score, double mean, String source, String feedback) {
        try {
            Path meta = best.resolve("meta.properties");
            Files.deleteIfExists(meta);
            Files.createDirectories(best);
            Files.writeString(best.resolve(persona.className() + ".java"), source, StandardCharsets.UTF_8);
            Files.writeString(best.resolve("report.txt"), feedback, StandardCharsets.UTF_8);
            copyTree(roundDir.resolve("classes"), best.resolve("classes"));
            Properties p = new Properties();
            p.setProperty("persona", persona.id());
            p.setProperty("displayName", persona.displayName());
            p.setProperty("className", persona.className());
            p.setProperty("round", Integer.toString(round));
            p.setProperty("score", Double.toString(score));
            p.setProperty("meanLapTime", Double.toString(mean));
            p.setProperty("model", client.modelName());
            p.setProperty("validated", "true");
            p.setProperty("sha256", DriverRegistry.sha256(source));
            p.setProperty("summary", persona.brief().split("\\.")[0] + ". Mean lap " + fmt(mean) + " s.");
            Path tmp = best.resolve("meta.properties.tmp");
            try (var w = Files.newBufferedWriter(tmp, StandardCharsets.UTF_8)) {
                p.store(w, "Written by the trainer after the validation gate passed");
            }
            Files.move(tmp, meta, StandardCopyOption.REPLACE_EXISTING);
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }

    private void log(Path dir, int round, String outcome, String detail, double score) {
        try {
            Files.createDirectories(dir);
            Path log = dir.resolve("log.md");
            if (!Files.exists(log)) Files.writeString(log, "# Training log\n\n| time | round | model | outcome | score | detail |\n|---|---|---|---|---|---|\n");
            String line = String.format(Locale.ROOT, "| %s | %d | %s | %s | %s | %s |%n",
                    LocalDateTime.now().format(DateTimeFormatter.ofPattern("yyyy-MM-dd HH:mm:ss")), round, client.modelName(),
                    outcome, Double.isNaN(score) ? "-" : fmt(score), detail.replace("|", "/").replace("\n", " "));
            Files.writeString(log, line, StandardOpenOption.APPEND);
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }

    private static int nextRoundNumber(Path history) {
        int max = 0;
        if (Files.isDirectory(history)) {
            try (DirectoryStream<Path> s = Files.newDirectoryStream(history, "round-*")) {
                for (Path p : s) {
                    try {
                        max = Math.max(max, Integer.parseInt(p.getFileName().toString().substring(6)));
                    } catch (NumberFormatException ignored) {

                    }
                }
            } catch (IOException e) {
                throw new UncheckedIOException(e);
            }
        }
        return max + 1;
    }

    private static Properties readMeta(Path best) {
        Path f = best.resolve("meta.properties");
        if (!Files.isRegularFile(f)) return null;
        Properties p = new Properties();
        try (Reader r = Files.newBufferedReader(f, StandardCharsets.UTF_8)) {
            p.load(r);
            return p;
        } catch (IOException e) {
            return null;
        }
    }

    private static String read(Path p) {
        try {
            return Files.isRegularFile(p) ? Files.readString(p, StandardCharsets.UTF_8) : null;
        } catch (IOException e) {
            return null;
        }
    }

    private static void write(Path p, String text) {
        try {
            Files.createDirectories(p.getParent());
            Files.writeString(p, text, StandardCharsets.UTF_8);
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }

    private static void copyTree(Path from, Path to) throws IOException {
        if (Files.exists(to)) {
            try (Stream<Path> walk = Files.walk(to)) {
                for (Path p : (Iterable<Path>) walk.sorted((a, b) -> b.compareTo(a))::iterator) Files.delete(p);
            }
        }
        try (Stream<Path> walk = Files.walk(from)) {
            for (Path p : (Iterable<Path>) walk.sorted()::iterator) {
                Path target = to.resolve(from.relativize(p).toString());
                if (Files.isDirectory(p)) Files.createDirectories(target);
                else Files.copy(p, target, StandardCopyOption.REPLACE_EXISTING);
            }
        }
    }

    private static String fmt(double v) {
        return Double.isFinite(v) ? String.format(Locale.ROOT, "%.3f", v) : "none";
    }

    private static final class Options {
        int rounds = 3;
        List<Persona> personas = Persona.ALL;
        String model = DEFAULT_MODEL;
        String tag;
        Path keyFile;
        boolean mock, help;
        int maxOutputTokens = 24_000;
        String reasoning;
        int traceRows = 40;
        Path driversDir = DriverRegistry.driversDir();

        static Options parse(String[] args) {
            Options o = new Options();
            for (int i = 0; i < args.length; i++) {
                String a = args[i];
                String v = i + 1 < args.length ? args[i + 1] : null;
                switch (a) {
                    case "--help", "-h" -> o.help = true;
                    case "--mock" -> o.mock = true;
                    case "--rounds" -> { o.rounds = positive(a, v); i++; }
                    case "--personas" -> {
                        int k = positive(a, v);
                        o.personas = Persona.ALL.subList(0, Math.min(k, Persona.ALL.size()));
                        i++;
                    }
                    case "--persona" -> {
                        List<Persona> list = new ArrayList<>();
                        for (String id : need(a, v).split(",")) list.add(Persona.byId(id.trim()));
                        o.personas = list;
                        i++;
                    }
                    case "--model" -> { o.model = need(a, v); i++; }
                    case "--tag" -> { o.tag = need(a, v); i++; }
                    case "--key-file" -> { o.keyFile = Path.of(need(a, v)); i++; }
                    case "--max-output-tokens" -> { o.maxOutputTokens = positive(a, v); i++; }
                    case "--reasoning" -> { o.reasoning = need(a, v); i++; }
                    case "--trace-rows" -> { o.traceRows = positive(a, v); i++; }
                    case "--drivers-dir" -> { o.driversDir = Path.of(need(a, v)).toAbsolutePath(); i++; }
                    default -> throw new IllegalArgumentException("Unknown option: " + a);
                }
            }
            return o;
        }

        private static String need(String option, String value) {
            if (value == null) throw new IllegalArgumentException(option + " needs a value");
            return value;
        }

        private static int positive(String option, String value) {
            try {
                int n = Integer.parseInt(need(option, value));
                if (n <= 0) throw new NumberFormatException();
                return n;
            } catch (NumberFormatException e) {
                throw new IllegalArgumentException(option + " needs a positive whole number");
            }
        }
    }
}
