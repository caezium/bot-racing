package botracing.drivers;

import botracing.sandbox.DriverCompiler;

import java.io.IOException;
import java.io.Reader;
import java.net.URISyntaxException;
import java.nio.charset.StandardCharsets;
import java.nio.file.DirectoryStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.ArrayList;
import java.util.HexFormat;
import java.util.List;
import java.util.Map;
import java.util.Properties;

public final class DriverRegistry {
        private static final Map<String, String> RIVAL_NAMES = Map.ofEntries(
                        Map.entry("aggressive", "Rafael Costa"),
                        Map.entry("aggressive-astra-6", "Maya Brooks"),
                        Map.entry("aggressive-astra-6-2", "Theo Vidal"),
                        Map.entry("aggressive-sol-6-1", "Kai Tanaka"),
                        Map.entry("defender", "Jonas Weber"),
                        Map.entry("defender-astra-6", "Nina Park"),
                        Map.entry("defender-astra-6-2", "Marco Silva"),
                        Map.entry("defender-sol-6-1", "Elena Ruiz"),
                        Map.entry("rookie", "Finn Adler"),
                        Map.entry("rookie-astra-6", "Hana Mori"),
                        Map.entry("rookie-astra-6-2", "Oliver Chan"),
                        Map.entry("rookie-sol-6-1", "Amir Rahman"),
                        Map.entry("smooth", "Sofia Rossi"),
                        Map.entry("smooth-astra-6", "Max Keller"),
                        Map.entry("smooth-astra-6-2", "Clara Laurent"),
                        Map.entry("smooth-sol-6-1", "Daniel Kim"),
                        Map.entry("nova-gemini-4-hydrogen-high", "Ana Duarte"),
                        Map.entry("orbit-gemini-4-neon-low", "Felix Bauer"),
                        Map.entry("pulse-gemini-4-carbon-low", "Rina Sato"),
                        Map.entry("vector-astra-6-3", "Luca Moretti"));

        private static String modelLabel(String model) {
                return switch (model) {
                        case "gpt-6-astra" -> "Astra 6";
                        case "gpt-6.2-astra" -> "Astra 6.2";
                        case "gpt-6.3-astra" -> "Astra 6.3";
                        case "gpt-6.1-sol" -> "Sol 6.1";
                        case "gpt-6.2-sol" -> "Sol 6.2";
                        case "gemini-4-neon-low" -> "Gemini 4 Neon";
                        case "gemini-4-carbon-low" -> "Gemini 4 Carbon";
                        case "gemini-4-hydrogen-high" -> "Gemini 4 Hydrogen";
                        default -> model;
                };
        }

        private static String style(String id) {
                return switch (id.split("-", 2)[0]) {
                        case "aggressive", "pulse" -> "Late braking";
                        case "defender", "nova" -> "Defensive";
                        case "smooth", "orbit" -> "Smooth";
                        case "rookie" -> "Cautious";
                        case "allrounder", "vector", "oscar", "lena" -> "All-rounder";
                        default -> "—";
                };
        }

        private DriverRegistry() {}

        public static Path home() {
                String configured = System.getProperty("botracing.home");
                if (configured != null) return Path.of(configured).toAbsolutePath().normalize();

                try {
                        Path code = Path.of(DriverRegistry.class.getProtectionDomain().getCodeSource().getLocation().toURI());
                        // Find the rivals beside the jar in a double-click build.
                        Path parent = code.getParent();
                        if (Files.isRegularFile(code) && parent != null && Files.isDirectory(parent.resolve("drivers"))) {
                                return parent;
                        }
                } catch (URISyntaxException | IllegalArgumentException ignored) {

                }
                return Path.of("").toAbsolutePath().normalize();
        }

        public static Path driversDir() {
                return home().resolve("drivers");
        }

        public static List<DriverEntry> baselines() {
                return List.of(
                                new DriverEntry("racing-line", "Alex Nolan", "Claude-written baseline with a planned racing line",
                                                DriverEntry.Kind.BASELINE, RacingLineDriver::new, "Claude", "Planned"),
                                new DriverEntry("centerline", "Emma Chen", "Claude-written baseline that follows the centerline",
                                                DriverEntry.Kind.BASELINE, CenterlineDriver::new, "Claude", "Centreline"));
        }

        public static List<DriverEntry> all() {
                List<DriverEntry> list = new ArrayList<>(baselines());
                list.addAll(trained(driversDir()));
                return list;
        }

        public static List<DriverEntry> trained(Path dir) {
                List<DriverEntry> list = new ArrayList<>();
                if (!Files.isDirectory(dir)) return list;
                List<Path> personas = new ArrayList<>();
                try (DirectoryStream<Path> stream = Files.newDirectoryStream(dir)) {
                        for (Path p : stream) if (Files.isDirectory(p)) personas.add(p);
                } catch (IOException e) {
                        return list;
                }
                personas.sort(null);
                for (Path persona : personas) {
                        DriverEntry entry = loadBest(persona.resolve("best"));
                        if (entry != null) list.add(entry);
                }
                return list;
        }

        public static DriverEntry loadBest(Path best) {
                Path metaFile = best.resolve("meta.properties");
                if (!Files.isRegularFile(metaFile)) return null;
                Properties meta = new Properties();
                try (Reader r = Files.newBufferedReader(metaFile, StandardCharsets.UTF_8)) {
                        meta.load(r);
                        String className = meta.getProperty("className");
                        if (className == null || !"true".equals(meta.getProperty("validated"))) return null;
                        String source = Files.readString(best.resolve(className + ".java"), StandardCharsets.UTF_8);
                        // Skip a saved driver if its source changed after validation.
                        if (!sha256(source).equals(meta.getProperty("sha256"))) return null;
                        DriverCompiler.Result compiled = DriverCompiler.loadCompiled(best.resolve("classes"), className);
                        if (!compiled.ok()) return null;
                        String id = meta.getProperty("persona", best.getParent().getFileName().toString());
                        String name = RIVAL_NAMES.getOrDefault(id, meta.getProperty("displayName", className));
                        String model = meta.getProperty("model", "unknown model");
                        String training = model + ", round " + meta.getProperty("round", "?");
                        String summary = meta.getProperty("summary");
                        String description = summary == null ? training : summary + " [" + training + "]";
                        return new DriverEntry(id, name, description, DriverEntry.Kind.TRAINED, compiled::newInstance,
                                        modelLabel(model), style(id));
                } catch (IOException | RuntimeException e) {
                        return null;
                }
        }

        public static DriverEntry find(String id) {
                for (DriverEntry e : all()) if (e.id().equals(id)) return e;
                return null;
        }

        public static String sha256(String text) {
                try {
                        MessageDigest digest = MessageDigest.getInstance("SHA-256");
                        return HexFormat.of().formatHex(digest.digest(text.getBytes(StandardCharsets.UTF_8)));
                } catch (NoSuchAlgorithmException e) {
                        throw new IllegalStateException(e);
                }
        }
}
