package botracing.sandbox;

import botracing.api.Driver;

import javax.tools.Diagnostic;
import javax.tools.DiagnosticCollector;
import javax.tools.JavaCompiler;
import javax.tools.JavaFileObject;
import javax.tools.StandardJavaFileManager;
import javax.tools.ToolProvider;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.net.MalformedURLException;
import java.net.URL;
import java.net.URLClassLoader;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.stream.Stream;

public final class DriverCompiler {
    private DriverCompiler() {}

    public static final class Result {
        private final List<String> problems;
        private final Class<? extends Driver> driverClass;

        private Result(List<String> problems, Class<? extends Driver> driverClass) {
            this.problems = problems;
            this.driverClass = driverClass;
        }

        public boolean ok() { return problems.isEmpty() && driverClass != null; }

        public List<String> problems() { return problems; }

        public Driver newInstance() {
            try {
                return driverClass.getDeclaredConstructor().newInstance();
            } catch (ReflectiveOperationException e) {
                throw new IllegalStateException("Cannot create " + driverClass.getName() + ": " + e, e);
            }
        }
    }

    public static Result compile(String source, String className, Path outputDir) {
        List<String> problems = new ArrayList<>(SourceScanner.scan(source, className));
        if (!problems.isEmpty()) return new Result(problems, null);
        try {
            Path classes = outputDir.resolve("classes");
            deleteTree(classes);
            Files.createDirectories(classes);
            Path file = outputDir.resolve(className + ".java");
            Files.writeString(file, source, StandardCharsets.UTF_8);

            JavaCompiler compiler = ToolProvider.getSystemJavaCompiler();
            if (compiler == null) {
                problems.add("No Java compiler available: run with a JDK, not a JRE");
                return new Result(problems, null);
            }
            DiagnosticCollector<JavaFileObject> diagnostics = new DiagnosticCollector<>();
            try (StandardJavaFileManager files = compiler.getStandardFileManager(diagnostics, Locale.ROOT, StandardCharsets.UTF_8)) {
                List<String> options = List.of("--release", "17", "-proc:none", "-nowarn",
                        "-classpath", apiClasspath(), "-d", classes.toString());
                boolean compiled = compiler.getTask(null, files, diagnostics, options, null,
                        files.getJavaFileObjects(file.toFile())).call();
                for (Diagnostic<? extends JavaFileObject> d : diagnostics.getDiagnostics()) {
                    if (d.getKind() == Diagnostic.Kind.ERROR) {
                        problems.add("compile error line " + d.getLineNumber() + ": " + d.getMessage(Locale.ROOT));
                    }
                }
                if (!compiled && problems.isEmpty()) problems.add("compilation failed");
            }
            if (!problems.isEmpty()) return new Result(trim(problems), null);

            try (Stream<Path> walk = Files.walk(classes)) {
                for (Path p : (Iterable<Path>) walk.filter(f -> f.toString().endsWith(".class")).sorted()::iterator) {
                    problems.addAll(BytecodeScanner.scan(Files.readAllBytes(p), p.getFileName().toString()));
                }
            }
            if (!problems.isEmpty()) return new Result(problems, null);
            return load(classes, className, problems);
        } catch (IOException e) {
            problems.add("I/O problem while compiling: " + e.getMessage());
            return new Result(problems, null);
        }
    }

    public static Result loadCompiled(Path classesDir, String className) {
        List<String> problems = new ArrayList<>();
        try (Stream<Path> walk = Files.walk(classesDir)) {
            for (Path p : (Iterable<Path>) walk.filter(f -> f.toString().endsWith(".class")).sorted()::iterator) {
                problems.addAll(BytecodeScanner.scan(Files.readAllBytes(p), p.getFileName().toString()));
            }
        } catch (IOException e) {
            problems.add("cannot read " + classesDir + ": " + e.getMessage());
        }
        if (!problems.isEmpty()) return new Result(problems, null);
        return load(classesDir, className, problems);
    }

    private static Result load(Path classes, String className, List<String> problems) {
        try {

            URLClassLoader loader = new URLClassLoader(new URL[]{classes.toUri().toURL()}, Driver.class.getClassLoader());
            Class<?> raw = Class.forName(className, false, loader);
            if (!Driver.class.isAssignableFrom(raw)) {
                problems.add(className + " does not implement botracing.api.Driver");
                return new Result(problems, null);
            }
            Class<? extends Driver> type = raw.asSubclass(Driver.class);
            type.getDeclaredConstructor();
            return new Result(problems, type);
        } catch (MalformedURLException | ClassNotFoundException | NoSuchMethodException | LinkageError e) {
            problems.add("cannot load " + className + ": " + e);
            return new Result(problems, null);
        }
    }

    private static String apiClasspath() {
        try {
            return Path.of(Driver.class.getProtectionDomain().getCodeSource().getLocation().toURI()).toString();
        } catch (Exception e) {
            return System.getProperty("java.class.path");
        }
    }

    private static List<String> trim(List<String> problems) {
        return problems.size() > 12 ? new ArrayList<>(problems.subList(0, 12)) : problems;
    }

    static void deleteTree(Path dir) {
        if (!Files.exists(dir)) return;
        try (Stream<Path> walk = Files.walk(dir)) {
            for (Path p : (Iterable<Path>) walk.sorted((a, b) -> b.compareTo(a))::iterator) Files.delete(p);
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }
}
