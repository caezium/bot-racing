package botracing.train;

import java.io.IOException;
import java.net.ProxySelector;
import java.net.URI;
import java.net.http.HttpClient;
import java.net.http.HttpRequest;
import java.net.http.HttpResponse;
import java.nio.charset.StandardCharsets;
import java.time.Duration;
import java.util.List;
import java.util.Map;

public final class OpenAIResponsesClient implements ModelClient {
    public static final String ENDPOINT = "https://api.openai.com/v1/responses";
    private static final int MAX_ATTEMPTS = 4;

    private final ApiKey key;
    private final String model;
    private final int maxOutputTokens;
    private final String reasoningEffort;
    private final HttpClient http;
    private final URI endpoint;

    public OpenAIResponsesClient(ApiKey key, String model, int maxOutputTokens, String reasoningEffort) {
        this(key, model, maxOutputTokens, reasoningEffort, URI.create(ENDPOINT));
    }

    OpenAIResponsesClient(ApiKey key, String model, int maxOutputTokens, String reasoningEffort, URI endpoint) {
        this.endpoint = endpoint;
        this.key = key;
        this.model = model;
        this.maxOutputTokens = maxOutputTokens;
        this.reasoningEffort = reasoningEffort;

        this.http = HttpClient.newBuilder().proxy(ProxySelector.getDefault()).connectTimeout(Duration.ofSeconds(30)).build();
    }

    @Override
    public String modelName() {
        return model;
    }

    String requestBody(String instructions, String input) {
        StringBuilder body = new StringBuilder("{");
        body.append("\"model\":").append(Json.quote(model));
        body.append(",\"instructions\":").append(Json.quote(instructions));
        body.append(",\"input\":").append(Json.quote(input));
        body.append(",\"max_output_tokens\":").append(maxOutputTokens);
        body.append(",\"store\":false");
        if (reasoningEffort != null) body.append(",\"reasoning\":{\"effort\":").append(Json.quote(reasoningEffort)).append('}');
        return body.append('}').toString();
    }

    @Override
    public Reply complete(String instructions, String input) throws IOException, InterruptedException {
        HttpRequest request = HttpRequest.newBuilder(endpoint)
                .timeout(Duration.ofMinutes(15))
                .header("Content-Type", "application/json")
                .header("Authorization", "Bearer " + key.reveal())
                .POST(HttpRequest.BodyPublishers.ofString(requestBody(instructions, input), StandardCharsets.UTF_8))
                .build();
        IOException last = null;
        for (int attempt = 1; attempt <= MAX_ATTEMPTS; attempt++) {
            HttpResponse<String> response;
            try {
                response = http.send(request, HttpResponse.BodyHandlers.ofString(StandardCharsets.UTF_8));
            } catch (IOException e) {
                last = new IOException("network error: " + redact(String.valueOf(e.getMessage())));
                backoff(attempt, null);
                continue;
            }
            int status = response.statusCode();
            if (status == 200) return parse(response.body());
            String message = errorMessage(response.body());
            if (status == 429 || status >= 500) {
                last = new IOException("HTTP " + status + ": " + message);
                System.out.println("      (API busy: HTTP " + status + ", retrying, attempt " + attempt + "/" + MAX_ATTEMPTS + ")");
                backoff(attempt, response.headers().firstValue("retry-after").orElse(null));
                continue;
            }

            throw new IOException("HTTP " + status + ": " + message);
        }
        throw last;
    }

    static Reply parse(String body) throws IOException {
        Object root;
        try {
            root = Json.parse(body);
        } catch (IllegalArgumentException e) {
            throw new IOException("unreadable API response: " + e.getMessage());
        }
        StringBuilder text = new StringBuilder();
        if (Json.at(root, "output") instanceof List<?> output) {
            for (Object item : output) {
                if (!"message".equals(Json.at(item, "type"))) continue;
                if (Json.at(item, "content") instanceof List<?> parts) {
                    for (Object part : parts) {
                        if ("output_text".equals(Json.at(part, "type")) && Json.at(part, "text") instanceof String s) text.append(s);
                    }
                }
            }
        }
        if (text.length() == 0 && Json.at(root, "output_text") instanceof String s) text.append(s);
        if (text.length() == 0) {
            Object reason = Json.at(root, "incomplete_details", "reason");
            throw new IOException("the model returned no text" + (reason != null ? " (incomplete: " + reason + "; try a larger --max-output-tokens)" : "")
                    + "; status " + Json.at(root, "status"));
        }
        long in = Json.at(root, "usage", "input_tokens") instanceof Double d ? d.longValue() : -1;
        long out = Json.at(root, "usage", "output_tokens") instanceof Double d ? d.longValue() : -1;
        return new Reply(text.toString(), in, out);
    }

    private String errorMessage(String body) {

        if (body == null || body.isBlank()) return "(empty response body)";
        try {
            Object root = Json.parse(body);
            Object msg = Json.at(root, "error", "message");
            if (msg instanceof String s) return redact(s);
            if (root instanceof Map<?, ?>) return "(no error message)";
        } catch (IllegalArgumentException ignored) {

        }
        return redact(body.length() > 300 ? body.substring(0, 300) + "..." : body);
    }

    String redact(String message) {
        String out = message.replace(key.reveal(), "[redacted]");
        return out.replaceAll("sk-[A-Za-z0-9_*\\-]{4,}", "sk-[redacted]");
    }

    private static void backoff(int attempt, String retryAfter) throws InterruptedException {
        long millis = 5000L * (1L << (attempt - 1));
        if (retryAfter != null) {
            try {
                millis = Math.max(1000, Math.min(120_000, (long) (Double.parseDouble(retryAfter) * 1000)));
            } catch (NumberFormatException ignored) {

            }
        }
        Thread.sleep(millis);
    }
}
