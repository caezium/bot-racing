package botracing.train;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;

public final class ApiKey {
    private final String value;
    private final String source;

    private ApiKey(String value, String source) {
        this.value = value;
        this.source = source;
    }

    public static ApiKey load(Path keyFile) {
        if (keyFile != null) {
            try {
                String text = Files.readString(keyFile, StandardCharsets.UTF_8).trim();
                if (text.isEmpty()) throw new IllegalStateException("The key file " + keyFile + " is empty.");
                if (text.contains("\n") || text.contains(" ")) throw new IllegalStateException("The key file " + keyFile + " must contain only the key on one line.");
                return new ApiKey(text, "key file " + keyFile.getFileName());
            } catch (IOException e) {
                throw new IllegalStateException("Cannot read the key file " + keyFile + " (" + e.getClass().getSimpleName() + ").");
            }
        }
        String env = System.getenv("OPENAI_API_KEY");
        if (env == null || env.isBlank()) {
            throw new IllegalStateException("No API key: set OPENAI_API_KEY or pass --key-file PATH (or use --mock for an offline test).");
        }
        return new ApiKey(env.trim(), "OPENAI_API_KEY");
    }

    String reveal() {
        return value;
    }

    public String source() {
        return source;
    }

    @Override
    public String toString() {
        return "ApiKey[redacted, from " + source + "]";
    }
}
