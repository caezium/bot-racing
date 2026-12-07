package botracing.sim;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

public final class LapTracker {
        private final Track track;
        private int nextGate;
        private int completedLaps;
        private double lapStartTick;
        private double lastGateTick;
        private final List<Double> lapTicks = new ArrayList<>();
        private final List<Double> sectorTicks = new ArrayList<>();

        public LapTracker(Track track) {
                this.track = track;
        }

        void start(double tick) {
                lapStartTick = tick;
                lastGateTick = tick;
        }

        // Track position alone does not count as a lap.
        public boolean update(double x0, double y0, double x1, double y1, int tick) {
                double f = track.crossing(nextGate, x0, y0, x1, y1);
                if (f < 0) return false;
                // The crossing can happen between two ticks.
                double when = tick - 1 + f;
                if (nextGate > 0) sectorTicks.add(when - lastGateTick);
                lastGateTick = when;
                if (nextGate == Track.GATE_COUNT) {
                        lapTicks.add(when - lapStartTick);
                        lapStartTick = when;
                        completedLaps++;
                        nextGate = 1;
                        return true;
                }
                nextGate++;
                return false;
        }

        public int nextGate() { return nextGate; }

        public int completedLaps() { return completedLaps; }

        public List<Double> lapTicks() { return Collections.unmodifiableList(lapTicks); }

        public List<Double> sectorTicks() { return Collections.unmodifiableList(sectorTicks); }

        public double currentLapTicks(int tick) { return tick - lapStartTick; }

        public double raceDistance(double trackS) {
                double length = track.length();
                if (nextGate == 0) {

                        double behind = trackS > length / 2 ? trackS - length : trackS;
                        return StrictMath.min(behind, 0);
                }
                // A shortcut past the next gate cannot improve race position.
                double lo = track.gateS(nextGate - 1), hi = track.gateS(nextGate);

                double s = trackS, center = (lo + hi) / 2;
                if (s - center > length / 2) s -= length;
                if (center - s > length / 2) s += length;
                s = MathUtil.clamp(s, lo, hi);
                return completedLaps * length + s;
        }

        public double lapFraction(double trackS) {
                double d = raceDistance(trackS) - completedLaps * track.length();
                return MathUtil.clamp(d / track.length(), 0, 1);
        }
}
