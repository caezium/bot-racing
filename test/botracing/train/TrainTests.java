package botracing.train;

import botracing.drivers.DriverEntry;
import botracing.drivers.DriverRegistry;
import botracing.gym.GymRunner;
import botracing.sim.TrackLibrary;
import botracing.train.MockModelClient.Canned;

import java.io.StringReader;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Properties;

/** The training loop with the fake model, and API-key safety. Lives in botracing.train to reach package-private helpers. */
public final class TrainTests {
    private TrainTests() {}

    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }

    private static Path tempDir(String name) throws Exception {
        Path dir = Path.of(System.getProperty("java.io.tmpdir"), "bot-racing-tests", name);
        if (Files.exists(dir)) {
            try (var walk = Files.walk(dir)) {
                for (Path p : (Iterable<Path>) walk.sorted((a, b) -> b.compareTo(a))::iterator) Files.delete(p);
            }
        }
        Files.createDirectories(dir);
        return dir;
    }

    /** Path of the drivers folder written by the mock training test (reused by the UI test). */
    public static Path mockDriversDir() {
        return Path.of(System.getProperty("java.io.tmpdir"), "bot-racing-tests", "train");
    }

    public static void mockTrainingLoop() throws Exception {
        Path drivers = tempDir("train");
        MockModelClient mock = new MockModelClient(List.of(Canned.BROKEN, Canned.NAN, Canned.VALID_SLOW,
                Canned.NONDETERMINISTIC, Canned.FORBIDDEN, Canned.STATIC_STATE, Canned.VALID_FAST));
        Trainer trainer = new Trainer(mock, drivers, 30);
        List<Trainer.PersonaSummary> results = trainer.train(List.of(Persona.byId("aggressive")), 7);
        Trainer.PersonaSummary s = results.get(0);
        check(s.accepted() == 2 && s.rejected() == 5, "accepted/rejected: " + s);
        check(s.bestRound() == 7 && Double.isFinite(s.bestScore()), "best is the faster round 7: " + s);

        Path dir = drivers.resolve("aggressive");
        for (int r = 1; r <= 7; r++) {
            Path round = dir.resolve(String.format("history/round-%03d", r));
            check(Files.isRegularFile(round.resolve("prompt.txt")) && Files.isRegularFile(round.resolve("response.txt"))
                    && Files.isRegularFile(round.resolve("report.txt")), "history for round " + r);
        }
        String log = Files.readString(dir.resolve("log.md"), StandardCharsets.UTF_8);
        check(log.lines().filter(l -> l.startsWith("| 20")).count() == 7, "seven log rows:\n" + log);
        check(log.contains("replay mismatch") && log.contains("compile error") && log.contains("steering NaN")
                && log.contains("System") && log.contains("static mutable"), "log explains each rejection:\n" + log);

        // Feedback reaches the model: round 2's prompt carries round 1's compile error, round 4's prompt the best version.
        check(mock.prompts().get(1).contains("compile error"), "compile error fed back");
        check(mock.prompts().get(2).contains("steering NaN"), "disqualification fed back");
        check(mock.prompts().get(3).contains("Current best accepted version") && mock.prompts().get(3).contains("Sector analysis"),
                "best version and sector analysis fed back");
        check(mock.prompts().get(0).contains("Class name: LateBrakerDriver"), "persona class requested");

        // The best folder is complete, and the game/gym registry lists it and can race it.
        String meta = Files.readString(dir.resolve("best/meta.properties"), StandardCharsets.UTF_8);
        check(meta.contains("round=7") && meta.contains("validated=true"), meta);
        List<DriverEntry> trained = DriverRegistry.trained(drivers);
        check(trained.size() == 1 && trained.get(0).displayName().equals("Rafael Costa"), "registry lists the trained driver: " + trained);
        GymRunner.Run run = GymRunner.solo(trained.get(0), TrackLibrary.load("harbor-loop"), 1, 1);
        check(run.subject().finished(), "trained driver finishes: " + run.subject().summaryLine());

        // Saved tagged drivers carry the persona's former name. The registry owns the racer label.
        Path bestMeta = dir.resolve("best/meta.properties");
        try {
            Properties legacyVariant = new Properties();
            legacyVariant.load(new StringReader(meta));
            legacyVariant.setProperty("persona", "aggressive-astra-6");
            legacyVariant.setProperty("model", "gpt-6-astra");
            legacyVariant.setProperty("displayName", "Blaze (astra-6)");
            try (var writer = Files.newBufferedWriter(bestMeta, StandardCharsets.UTF_8)) {
                legacyVariant.store(writer, null);
            }
            DriverEntry variant = DriverRegistry.loadBest(bestMeta.getParent());
            check(variant != null && variant.displayName().equals("Maya Brooks")
                    && variant.model().equals("Astra 6") && variant.style().equals("Late braking"), "legacy variant gets a distinct racer label");
        } finally {
            Files.writeString(bestMeta, meta, StandardCharsets.UTF_8);
        }

        // A tampered source is no longer listed.
        Path src = dir.resolve("best/LateBrakerDriver.java");
        String original = Files.readString(src, StandardCharsets.UTF_8);
        Files.writeString(src, original + "\n// edited\n", StandardCharsets.UTF_8);
        check(DriverRegistry.trained(drivers).isEmpty(), "edited source is rejected by the hash check");
        Files.writeString(src, original, StandardCharsets.UTF_8);

        // A second session continues numbering and only replaces the best when it improves.
        Trainer again = new Trainer(new MockModelClient(List.of(Canned.VALID_SLOW)), drivers, 30);
        Trainer.PersonaSummary s2 = again.train(List.of(Persona.byId("aggressive")), 1).get(0);
        check(Files.isDirectory(dir.resolve("history/round-008")), "round numbering continues");
        check(!s2.improved() && s2.bestRound() == 7, "slower version does not replace the best: " + s2);
    }

    /**
     * Runs the real HTTP client against a fake local Responses endpoint: checks the
     * Authorization header, one 429 retry, and that a 401 error message is redacted.
     */
    private static void localServerRoundTrip(ApiKey key, String fake, String okBody) throws Exception {
        com.sun.net.httpserver.HttpServer server;
        try {
            server = com.sun.net.httpserver.HttpServer.create(new java.net.InetSocketAddress("127.0.0.1", 0), 0);
        } catch (java.io.IOException e) {
            System.out.println("      (skipped local HTTP round trip: cannot bind a local port here: " + e.getMessage() + ")");
            return;
        }
        int[] calls = {0};
        String[] seenAuth = {null}, seenBody = {null};
        server.createContext("/v1/responses", exchange -> {
            calls[0]++;
            seenAuth[0] = exchange.getRequestHeaders().getFirst("Authorization");
            seenBody[0] = new String(exchange.getRequestBody().readAllBytes(), StandardCharsets.UTF_8);
            byte[] out;
            int status;
            if (calls[0] == 1) {
                status = 429;
                exchange.getResponseHeaders().add("retry-after", "1");
                out = "{\"error\":{\"message\":\"Rate limit\"}}".getBytes(StandardCharsets.UTF_8);
            } else if (seenBody[0].contains("\"model\":\"bad-model\"")) {
                status = 401;
                out = ("{\"error\":{\"message\":\"Incorrect API key provided: " + fake + "\"}}").getBytes(StandardCharsets.UTF_8);
            } else {
                status = 200;
                out = okBody.getBytes(StandardCharsets.UTF_8);
            }
            exchange.sendResponseHeaders(status, out.length);
            exchange.getResponseBody().write(out);
            exchange.close();
        });
        server.start();
        try {
            java.net.URI uri = java.net.URI.create("http://127.0.0.1:" + server.getAddress().getPort() + "/v1/responses");
            ModelClient.Reply reply = new OpenAIResponsesClient(key, "gpt-6.2-sol", 2000, null, uri).complete("rules", "go");
            check(calls[0] == 2, "retried once after 429: " + calls[0]);
            check(("Bearer " + fake).equals(seenAuth[0]), "Authorization header carries the key");
            check(reply.text().contains("class A {}"), "reply parsed over HTTP");
            try {
                new OpenAIResponsesClient(key, "bad-model", 2000, null, uri).complete("rules", "go");
                throw new AssertionError("401 accepted");
            } catch (java.io.IOException e) {
                check(e.getMessage().startsWith("HTTP 401") && !e.getMessage().contains(fake), "401 message redacted: " + e.getMessage());
            }
        } finally {
            server.stop(0);
        }
    }

    public static void keySafetyAndParsing() throws Exception {
        String fake = "sk-test-NOT-A-REAL-KEY-0123456789abcdef";
        Path keyFile = tempDir("key").resolve("key.txt");
        Files.writeString(keyFile, fake + "\n", StandardCharsets.UTF_8);
        ApiKey key = ApiKey.load(keyFile);
        check(key.reveal().equals(fake), "key read from file");
        check(!key.toString().contains(fake) && !key.source().contains(fake), "toString/source are redacted");

        OpenAIResponsesClient client = new OpenAIResponsesClient(key, "gpt-6.2-sol", 1000, null);
        String body = client.requestBody("rules", "write a driver");
        check(!body.contains(fake), "key is not in the request body");
        check(body.contains("\"model\":\"gpt-6.2-sol\"") && body.contains("\"input\":\"write a driver\""), body);
        String echoed = "Incorrect API key provided: " + fake + ". Also sk-proj-abc***xyz.";
        String red = client.redact(echoed);
        check(!red.contains(fake) && !red.contains("abc***xyz"), "redacted: " + red);

        Files.writeString(keyFile, "", StandardCharsets.UTF_8);
        try {
            ApiKey.load(keyFile);
            throw new AssertionError("empty key file accepted");
        } catch (IllegalStateException expected) {
            check(!expected.getMessage().contains(fake), "error message has no key");
        }

        String response = """
                {"id":"resp_1","status":"completed","output":[
                  {"type":"reasoning","summary":[]},
                  {"type":"message","role":"assistant","content":[{"type":"output_text","text":"Here:\\n```java\\nclass A {}\\n```","annotations":[]}]}
                ],"usage":{"input_tokens":1200,"output_tokens":3400,"total_tokens":4600}}
                """;
        ModelClient.Reply reply = OpenAIResponsesClient.parse(response);
        check(reply.text().contains("class A {}") && reply.inputTokens() == 1200 && reply.outputTokens() == 3400, "parsed: " + reply);
        check("class A {}\n".equals(PromptBuilder.extractJava(reply.text())), "extracts the code block");
        try {
            OpenAIResponsesClient.parse("{\"status\":\"incomplete\",\"incomplete_details\":{\"reason\":\"max_output_tokens\"},\"output\":[]}");
            throw new AssertionError("empty output accepted");
        } catch (java.io.IOException expected) {
            check(expected.getMessage().contains("incomplete: max_output_tokens"), expected.getMessage());
        }
        check(Json.quote("a\"b\n").equals("\"a\\\"b\\n\""), "JSON escaping");

        localServerRoundTrip(key, fake, response);

        // Nothing the trainer wrote in the mock test contains anything key-like.
        Path drivers = mockDriversDir();
        if (Files.isDirectory(drivers)) {
            try (var walk = Files.walk(drivers)) {
                for (Path p : (Iterable<Path>) walk.filter(Files::isRegularFile).filter(f -> !f.toString().endsWith(".class"))::iterator) {
                    check(!Files.readString(p, StandardCharsets.UTF_8).contains("sk-"), "no key-like text in " + p);
                }
            }
        }
    }
}
