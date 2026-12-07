package botracing.sim;

public record RaceConfig(int laps, long seed, int maxTicksPerLap, int noProgressTicks,
                                                  DriverSlot.TimeBudget budget, boolean shuffleGrid) {

        public static RaceConfig gym(int laps, long seed) {
                return new RaceConfig(laps, seed, 7200, 1800, DriverSlot.TimeBudget.DEFAULT, true);
        }

        // Keep the player last on the starting grid.
        public static RaceConfig game(int laps, long seed) {
                return new RaceConfig(laps, seed, 7200, 1800, null, false);
        }
}
