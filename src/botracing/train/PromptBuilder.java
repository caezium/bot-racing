package botracing.train;

import java.io.IOException;
import java.io.InputStream;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

public final class PromptBuilder {
    private static final Pattern JAVA_BLOCK = Pattern.compile("```(?:java|Java)?\\s*\\n(.*?)```", Pattern.DOTALL);
    private static final int MAX_FEEDBACK_CHARS = 14_000;

    private PromptBuilder() {}

    public static String guide() {
        try (InputStream in = PromptBuilder.class.getResourceAsStream("/driver-guide.md")) {
            if (in == null) throw new IllegalStateException("driver-guide.md is missing from the build");
            return new String(in.readAllBytes(), StandardCharsets.UTF_8);
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }

    public static String instructions() {
        return "You are an expert racing-AI programmer. You write and improve Java driver programs for the "
                + "Bot Racing simulator described below. Follow the contract exactly.\n\n"
                + guide()
                + "\n\n## Output format\nReply with exactly one ```java code block containing the complete source "
                + "file of the requested class (no package line), followed by at most 5 short bullet points about "
                + "what you changed. Never return partial code or placeholders.";
    }

    public static String input(Persona persona, int round, int rounds, double referenceMean,
                               String bestSource, String bestFeedback, String lastSource, String lastFeedback) {
        StringBuilder sb = new StringBuilder();
        sb.append("Persona: ").append(persona.displayName()).append(" (").append(persona.id()).append(")\n");
        sb.append("Class name: ").append(persona.className()).append('\n');
        sb.append("Driving style: ").append(persona.brief()).append('\n');
        sb.append(persona.scoringRule(referenceMean)).append('\n');
        sb.append("Training round ").append(round).append(" of ").append(rounds).append(" in this session.\n\n");
        if (bestSource == null) {
            sb.append("There is no accepted version yet. Write the first version of ").append(persona.className())
                    .append(". It must pass validation; a safe driver that finishes is worth more than a fast one that crashes.\n");
        } else {
            sb.append("## Current best accepted version\n```java\n").append(bestSource).append("\n```\n");
            sb.append("## Its results\n").append(clip(bestFeedback)).append('\n');
        }
        if (lastSource != null) {
            sb.append("\n## Your previous attempt (NOT accepted or not better)\n```java\n").append(lastSource).append("\n```\n");
            sb.append("## What happened\n").append(clip(lastFeedback)).append('\n');
        }
        sb.append("\nWrite an improved complete version of ").append(persona.className())
                .append(" that keeps the persona's style. Fix every problem listed. Use the sector analysis to find where time is lost.\n");
        return sb.toString();
    }

    private static String clip(String text) {
        if (text == null) return "(none)";
        return text.length() <= MAX_FEEDBACK_CHARS ? text : text.substring(0, MAX_FEEDBACK_CHARS) + "\n...(truncated)";
    }

    public static String extractJava(String reply) {
        Matcher m = JAVA_BLOCK.matcher(reply);
        String best = null;
        while (m.find()) {
            String block = m.group(1).trim();
            if (best == null || block.length() > best.length()) best = block;
        }
        if (best != null) return best + "\n";
        if (reply.contains("class ") && reply.contains("implements Driver")) return reply.trim() + "\n";
        return null;
    }
}
