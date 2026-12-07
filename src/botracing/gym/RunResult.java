package botracing.gym;

import botracing.sim.Car;
import botracing.sim.DriverSlot;
import botracing.sim.Race;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public record RunResult(String name, String status, String reason, int position, List<Double> lapTimes,
                                                List<Double> sectorTimes, double totalTime, double offRoadSeconds, int wallHits,
                                                int contacts, int resets, double topSpeed, double initMillis, double avgDecideMillis,
                                                double maxDecideMillis) {

        // Convert ticks to seconds for the race results.
        public static RunResult of(Race race, Car car) {
                DriverSlot slot = race.slot(car.index());
                List<Double> laps = new ArrayList<>(), sectors = new ArrayList<>();
                for (double t : car.laps().lapTicks()) laps.add(t / Race.TICKS_PER_SECOND);
                for (double t : car.laps().sectorTicks()) sectors.add(t / Race.TICKS_PER_SECOND);
                double total = car.status() == Car.Status.FINISHED
                                ? (car.finishTick() - Race.COUNTDOWN_TICKS) / Race.TICKS_PER_SECOND : Double.NaN;
                return new RunResult(car.name(), car.status().name(), car.statusReason(), race.standings().indexOf(car) + 1,
                                List.copyOf(laps), List.copyOf(sectors), total, car.offRoadTicks() / (double) Race.TICKS_PER_SECOND,
                                car.wallHits(), car.contacts(), car.resets(), car.topSpeed(), slot.initMillis(),
                                slot.averageMillis(), slot.maxMillis());
        }

        public boolean finished() { return "FINISHED".equals(status); }

        public boolean disqualified() { return "DISQUALIFIED".equals(status); }

        public double bestLap() {
                double best = Double.NaN;
                for (double t : lapTimes) if (Double.isNaN(best) || t < best) best = t;
                return best;
        }

        public static String clock(double seconds) {
                if (!Double.isFinite(seconds)) return "--:--.---";
                long ms = Math.round(seconds * 1000);
                return String.format(Locale.ROOT, "%d:%02d.%03d", ms / 60000, (ms / 1000) % 60, ms % 1000);
        }

        public String summaryLine() {
                StringBuilder sb = new StringBuilder();
                sb.append(String.format(Locale.ROOT, "P%d %-24s %-12s", position, name, status));
                if (finished()) sb.append(" total ").append(clock(totalTime));
                sb.append(" laps ");
                if (lapTimes.isEmpty()) sb.append("-");
                for (int i = 0; i < lapTimes.size(); i++) sb.append(i == 0 ? "" : " / ").append(String.format(Locale.ROOT, "%.3f", lapTimes.get(i)));
                sb.append(String.format(Locale.ROOT, " | off-road %.1fs walls %d contacts %d top %.1f m/s | decide avg %.4f ms max %.2f ms",
                                offRoadSeconds, wallHits, contacts, topSpeed, avgDecideMillis, maxDecideMillis));
                if (!reason.isEmpty()) sb.append(" | ").append(reason);
                return sb.toString();
        }
}
