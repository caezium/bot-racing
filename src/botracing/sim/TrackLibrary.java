package botracing.sim;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

public final class TrackLibrary {

        public static final List<String> SUITE = List.of("harbor-loop", "pine-esses", "quarry-hairpins");

        private static final Map<String, Track> CACHE = new LinkedHashMap<>();

        private TrackLibrary() {}

        // Reuse the track after it has been loaded once.
        public static synchronized Track load(String id) {
                Track cached = CACHE.get(id);
                if (cached != null) return cached;
                try (InputStream in = TrackLibrary.class.getResourceAsStream("/tracks/" + id + ".track")) {
                        if (in == null) throw new IllegalArgumentException("Unknown track: " + id + " (known: " + SUITE + ")");
                        Track track = parse(id, new String(in.readAllBytes(), StandardCharsets.UTF_8));
                        CACHE.put(id, track);
                        return track;
                } catch (IOException e) {
                        throw new UncheckedIOException(e);
                }
        }

        public static List<Track> suite() {
                List<Track> tracks = new ArrayList<>();
                for (String id : SUITE) tracks.add(load(id));
                return tracks;
        }

        public static Track parse(String id, String text) {
                String name = id;
                double width = 14;
                List<double[]> points = new ArrayList<>();
                boolean inPoints = false;
                try (BufferedReader reader = new BufferedReader(new InputStreamReader(
                                new java.io.ByteArrayInputStream(text.getBytes(StandardCharsets.UTF_8)), StandardCharsets.UTF_8))) {
                        String line;
                        while ((line = reader.readLine()) != null) {
                                int hash = line.indexOf('#');
                                if (hash >= 0) line = line.substring(0, hash);
                                line = line.trim();
                                if (line.isEmpty()) continue;
                                if (inPoints) {
                                        String[] parts = line.split("\\s+");
                                        points.add(new double[]{Double.parseDouble(parts[0]), Double.parseDouble(parts[1])});
                                } else if (line.equals("points")) {
                                        inPoints = true;
                                } else {
                                        String[] kv = line.split("=", 2);
                                        String key = kv[0].trim(), value = kv.length > 1 ? kv[1].trim() : "";
                                        if (key.equals("name")) name = value;
                                        else if (key.equals("width")) width = Double.parseDouble(value);
                                }
                        }
                } catch (IOException e) {
                        throw new UncheckedIOException(e);
                }
                return new Track(id, name, width, points);
        }
}
