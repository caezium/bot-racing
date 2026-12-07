package botracing.sandbox;

import java.util.ArrayList;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

public final class SourceScanner {

    private record Rule(Pattern pattern, String reason) {}

    private static final List<Rule> RULES = List.of(
            rule("\\bjava\\.io\\b|\\bjava\\.nio\\b", "file I/O (java.io / java.nio)"),
            rule("\\bjava\\.net\\b|\\bHttpClient\\b|\\bSocket\\b", "network access"),
            rule("\\breflect\\b|\\bgetClass\\s*\\(|\\.class\\b|\\bClass\\s*\\.|\\bClassLoader\\b|\\bMethodHandle|\\bjava\\.lang\\.invoke\\b|\\bVarHandle\\b",
                    "reflection or class loading"),
            rule("\\bThread\\b|\\bRunnable\\b|\\bExecutor|\\bconcurrent\\b|\\bsynchronized\\b|\\bvolatile\\b|\\bparallel\\s*\\(|\\bparallelStream\\b|\\bTimer\\b|\\bForkJoin",
                    "threads or concurrency"),
            rule("\\bSystem\\b|\\bRuntime\\b|\\bProcess(Builder)?\\b|\\bShutdown", "System/Runtime/process access (includes clocks)"),
            rule("\\bRandom\\b|\\bMath\\s*\\.\\s*random\\b|\\bThreadLocalRandom\\b|\\bSecureRandom\\b|\\bUUID\\b",
                    "randomness (drivers must be deterministic)"),
            rule("\\bnative\\b|\\bUnsafe\\b|\\bsun\\.|\\bjdk\\.|\\bjava\\.awt\\b|\\bjavax\\.", "native or platform APIs"),
            rule("\\bInstant\\b|\\bLocalDate|\\bLocalTime|\\bClock\\b|\\bjava\\.time\\b|\\bnanoTime\\b|\\bcurrentTimeMillis\\b", "clocks"),
            rule("\\bfinalize\\s*\\(", "finalizers"));

    private static final Pattern IMPORT = Pattern.compile("^\\s*import\\s+(static\\s+)?([\\w.]+(\\.\\*)?)\\s*;", Pattern.MULTILINE);
    private static final Pattern PACKAGE = Pattern.compile("^\\s*package\\s+", Pattern.MULTILINE);
    private static final Pattern CLASS_NAME = Pattern.compile("\\bpublic\\s+(?:final\\s+)?class\\s+(\\w+)");

    private SourceScanner() {}

    private static Rule rule(String regex, String reason) {
        return new Rule(Pattern.compile(regex), reason);
    }

    public static List<String> scan(String source, String expectedClassName) {
        List<String> problems = new ArrayList<>();
        if (source.length() > 60_000) problems.add("source is longer than 60,000 characters");
        String code = stripCommentsAndStrings(source);
        if (PACKAGE.matcher(code).find()) problems.add("remove the package statement (drivers live in the default package)");
        Matcher cls = CLASS_NAME.matcher(code);
        if (!cls.find()) problems.add("no 'public class " + expectedClassName + "' found");
        else if (!cls.group(1).equals(expectedClassName))
            problems.add("the public class must be named " + expectedClassName + " (found " + cls.group(1) + ")");
        if (!code.contains("implements Driver") && !code.contains("implements botracing.api.Driver"))
            problems.add("the class must implement Driver");
        Matcher imp = IMPORT.matcher(code);
        while (imp.find()) {
            String name = imp.group(2);
            boolean allowed = name.startsWith("botracing.api.") || (name.startsWith("java.util.")
                    && !name.startsWith("java.util.concurrent") && !name.contains("Random") && !name.startsWith("java.util.logging"));
            if (imp.group(1) != null && name.startsWith("java.lang.Math.")) allowed = true;
            if (imp.group(1) != null && name.startsWith("java.lang.StrictMath.")) allowed = true;
            if (!allowed) problems.add("import not allowed: " + name + " (only botracing.api.* and java.util.*)");
        }
        for (Rule r : RULES) {
            Matcher m = r.pattern().matcher(code);
            if (m.find()) problems.add("forbidden: " + r.reason() + " - found '" + m.group().trim() + "' on line " + lineOf(code, m.start()));
        }
        return problems;
    }

    public static String className(String source) {
        Matcher m = CLASS_NAME.matcher(stripCommentsAndStrings(source));
        return m.find() ? m.group(1) : null;
    }

    private static int lineOf(String text, int index) {
        int line = 1;
        for (int i = 0; i < index; i++) if (text.charAt(i) == '\n') line++;
        return line;
    }

    static String stripCommentsAndStrings(String s) {
        StringBuilder out = new StringBuilder(s.length());
        int i = 0, n = s.length();
        while (i < n) {
            char c = s.charAt(i);
            if (c == '/' && i + 1 < n && s.charAt(i + 1) == '/') {
                while (i < n && s.charAt(i) != '\n') { out.append(' '); i++; }
            } else if (c == '/' && i + 1 < n && s.charAt(i + 1) == '*') {
                while (i < n && !(s.charAt(i) == '*' && i + 1 < n && s.charAt(i + 1) == '/')) {
                    out.append(s.charAt(i) == '\n' ? '\n' : ' ');
                    i++;
                }
                if (i < n) { out.append("  "); i += 2; }
            } else if (c == '"' || c == '\'') {
                char quote = c;
                out.append(c);
                i++;
                while (i < n && s.charAt(i) != quote) {
                    if (s.charAt(i) == '\\') { out.append(' '); i++; }
                    if (i < n) { out.append(s.charAt(i) == '\n' ? '\n' : ' '); i++; }
                }
                if (i < n) { out.append(quote); i++; }
            } else {
                out.append(c);
                i++;
            }
        }
        return out.toString();
    }
}
