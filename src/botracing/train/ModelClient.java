package botracing.train;

import java.io.IOException;

public interface ModelClient {

    record Reply(String text, long inputTokens, long outputTokens) {}

    Reply complete(String instructions, String input) throws IOException, InterruptedException;

    String modelName();
}
