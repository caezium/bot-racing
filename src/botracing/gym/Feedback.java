package botracing.gym;

import botracing.sim.Track;
import botracing.sim.TrackLibrary;

import java.util.List;
import java.util.Locale;

public final class Feedback {
    private Feedback() {}

    public static String forModel(ValidationGate.Report report, ValidationGate.Report reference, int maxTraceRows) {
        StringBuilder sb = new StringBuilder();
        sb.append(report.text());
        if (report.suite().isEmpty()) return sb.toString();
        sb.append("\nSector analysis, first seed of each track (12 gates per lap; sector k runs from gate k-1 to gate k):\n");
        for (int i = 0; i < report.suite().size(); i += ValidationGate.SEEDS.length) {
            GymRunner.Run run = report.suite().get(i);
            RunResult mine = run.subject();
            Track track = TrackLibrary.load(run.trackId());
            sb.append(String.format(Locale.ROOT, "  %s seed %d:", run.trackId(), run.seed()));
            List<Double> s = mine.sectorTimes();
            List<Double> ref = reference != null && i < reference.suite().size() ? reference.suite().get(i).subject().sectorTimes() : List.of();
            if (s.isEmpty()) {
                sb.append(" no sectors completed\n");
                continue;
            }
            sb.append('\n');
            int worst = -1;
            double worstDelta = Double.NEGATIVE_INFINITY;
            for (int k = 0; k < s.size() && k < Track.GATE_COUNT; k++) {
                double start = track.gateS(k), end = track.gateS(k + 1);
                sb.append(String.format(Locale.ROOT, "    S%-2d %6.0f-%-6.0fm %s %6.2fs", k + 1, start, end, bend(track, start, end), s.get(k)));
                if (k < ref.size()) {
                    double d = s.get(k) - ref.get(k);
                    sb.append(String.format(Locale.ROOT, "  ref %6.2fs  delta %+.2fs", ref.get(k), d));
                    if (d > worstDelta) { worstDelta = d; worst = k; }
                }
                sb.append('\n');
            }
            if (worst >= 0) sb.append(String.format(Locale.ROOT, "    biggest loss: S%d (%+.2fs)%n", worst + 1, worstDelta));
        }
        sb.append("\nOff-road moments (first run of each track):\n");
        for (int i = 0; i < report.suite().size(); i += ValidationGate.SEEDS.length) {
            GymRunner.Run run = report.suite().get(i);
            sb.append("  ").append(run.trackId()).append(": ").append(offRoad(run)).append('\n');
        }
        GymRunner.Run first = report.suite().get(0);
        List<String> rows = first.telemetry().rows();
        int step = Math.max(1, (rows.size() + maxTraceRows - 1) / Math.max(1, maxTraceRows));
        sb.append("\nTelemetry trace, ").append(first.trackId()).append(" seed ").append(first.seed())
                .append(" (every ").append(step * Telemetry.INTERVAL).append(" ticks):\n").append(Telemetry.HEADER).append('\n');
        for (int r = 0; r < rows.size(); r += step) sb.append(rows.get(r)).append('\n');
        return sb.toString();
    }

    private static String bend(Track track, double start, double end) {
        double maxK = 0;
        for (double s = start; s < end; s += 2) {
            double k = track.sample(s).curvature();
            if (Math.abs(k) > Math.abs(maxK)) maxK = k;
        }
        if (Math.abs(maxK) < 1.0 / 300) return "straight    ";
        return String.format(Locale.ROOT, "R%4.0fm %-5s", 1 / Math.abs(maxK), maxK > 0 ? "right" : "left");
    }

    private static String offRoad(GymRunner.Run run) {
        StringBuilder sb = new StringBuilder();
        int count = 0;
        boolean inside = false;
        for (String row : run.telemetry().rows()) {
            String[] f = row.split(",");
            boolean off = f[10].equals("0");
            if (off && !inside && count < 8) {
                sb.append(count == 0 ? "" : "; ").append("s=").append(f[6]).append("m offset ").append(f[7]).append("m speed ").append(f[5]);
                count++;
            }
            inside = off;
        }
        return count == 0 ? "none" : sb.toString();
    }
}
