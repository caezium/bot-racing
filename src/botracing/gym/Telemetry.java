package botracing.gym;

import botracing.api.Controls;
import botracing.sim.Car;
import botracing.sim.Race;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

public final class Telemetry {

    public static final int INTERVAL = 12;
    public static final String HEADER = "tick,car,x,y,heading,speed,s,offset,lap,gate,on_road,throttle,brake,steering,boost";

    private final List<String> rows = new ArrayList<>();
    private final List<Long> hashes = new ArrayList<>();

    public void record(Race race) {
        hashes.add(race.stateHash());
        int tick = race.tick();
        if (tick % INTERVAL != 0 || !race.started()) return;
        for (Car c : race.cars()) {
            if (!c.isActive()) continue;
            Controls u = c.applied();
            rows.add(String.format(Locale.ROOT, "%d,%d,%.2f,%.2f,%.3f,%.2f,%.1f,%.2f,%d,%d,%d,%.3f,%.3f,%.3f,%.3f",
                    tick, c.index(), c.x(), c.y(), c.heading(), c.speed(), c.projection().s(), c.projection().offset(),
                    c.laps().completedLaps(), c.laps().nextGate(), c.onRoad() ? 1 : 0,
                    u.throttle, u.brake, u.steering, u.boost));
        }
    }

    public List<String> rows() { return Collections.unmodifiableList(rows); }

    public List<Long> hashes() { return Collections.unmodifiableList(hashes); }

    public void write(Path dir, String base, List<String> events, List<RunResult> results) throws IOException {
        Files.createDirectories(dir);
        List<String> csv = new ArrayList<>();
        csv.add(HEADER);
        csv.addAll(rows);
        Files.write(dir.resolve(base + ".csv"), csv, StandardCharsets.UTF_8);
        List<String> text = new ArrayList<>();
        text.add("# results");
        for (RunResult r : results) text.add(r.summaryLine());
        text.add("# events");
        text.addAll(events);
        Files.write(dir.resolve(base + ".events.txt"), text, StandardCharsets.UTF_8);
    }
}
