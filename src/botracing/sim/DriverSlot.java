package botracing.sim;

import botracing.api.Controls;
import botracing.api.Driver;
import botracing.api.Observation;
import botracing.api.TrackInfo;

public final class DriverSlot {

        public record TimeBudget(double initMillis, double averageMillis, double maxMillis) {

                public static final TimeBudget DEFAULT = new TimeBudget(1000, 2.0, 50);
        }

        private final Driver driver;
        private final String name;
        private final TimeBudget budget;
        private boolean disqualified;
        private String problem = "";
        private long decideNanos;
        private long maxDecideNanos;
        private long initNanos;
        private int decisions;
        private Observation lastObservation;
        private Controls lastDecision;

        public Observation lastObservation() { return lastObservation; }
        public Controls lastDecision() { return lastDecision; }

        public DriverSlot(Driver driver, String name, TimeBudget budget) {
                this.driver = driver;
                this.name = name;
                this.budget = budget;
        }

        public boolean init(TrackInfo info) {
                long start = System.nanoTime();
                try {
                        driver.init(info);
                } catch (Throwable t) {
                        disqualify("init threw " + describe(t));
                        return false;
                }
                initNanos = System.nanoTime() - start;
                if (budget != null && initNanos / 1e6 > budget.initMillis()) {
                        disqualify(String.format(java.util.Locale.ROOT, "init took %.1f ms (limit %.0f ms)", initNanos / 1e6, budget.initMillis()));
                        return false;
                }
                return true;
        }

        public Controls decide(Observation obs, int tick) {
                if (disqualified) return null;
                Controls c;
                long start = System.nanoTime();
                try {
                        c = driver.decide(obs);
                } catch (Throwable t) {
                        disqualify("tick " + tick + ": decide threw " + describe(t));
                        return null;
                }
                long took = System.nanoTime() - start;
                decisions++;
                decideNanos += took;
                maxDecideNanos = Math.max(maxDecideNanos, took);
                if (c == null) {
                        disqualify("tick " + tick + ": decide returned null");
                        return null;
                }
                String bad = c.problem();
                if (bad != null) {
                        disqualify("tick " + tick + ": invalid output, " + bad);
                        return null;
                }
                if (budget != null) {
                        if (took / 1e6 > budget.maxMillis()) {
                                disqualify(String.format(java.util.Locale.ROOT, "tick %d: decision took %.1f ms (limit %.0f ms)", tick, took / 1e6, budget.maxMillis()));
                                return null;
                        }

                        if (decisions >= 120 && averageMillis() > budget.averageMillis()) {
                                disqualify(String.format(java.util.Locale.ROOT, "tick %d: average decision %.3f ms (limit %.1f ms)", tick, averageMillis(), budget.averageMillis()));
                                return null;
                        }
                }
                // Keep the validated input and output together. Physics applies this command one tick later.
                lastObservation = obs;
                lastDecision = c;
                return c;
        }

        private void disqualify(String reason) {
                if (!disqualified) {
                        disqualified = true;
                        problem = reason;
                }
        }

        private static String describe(Throwable t) {
                String msg = t.getMessage();
                return t.getClass().getSimpleName() + (msg == null ? "" : ": " + msg);
        }

        public String name() { return name; }
        public boolean disqualified() { return disqualified; }
        public String problem() { return problem; }
        public int decisions() { return decisions; }
        public double initMillis() { return initNanos / 1e6; }
        public double averageMillis() { return decisions == 0 ? 0 : decideNanos / 1e6 / decisions; }
        public double maxMillis() { return maxDecideNanos / 1e6; }
}
