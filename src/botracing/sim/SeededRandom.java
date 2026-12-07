package botracing.sim;

public final class SeededRandom {
        private long state;

        public SeededRandom(long seed) {
                state = seed;
        }

        public long nextLong() {
                long z = (state += 0x9E3779B97F4A7C15L);
                z = (z ^ (z >>> 30)) * 0xBF58476D1CE4E5B9L;
                z = (z ^ (z >>> 27)) * 0x94D049BB133111EBL;
                return z ^ (z >>> 31);
        }

        public double nextDouble() {
                return (nextLong() >>> 11) * 0x1.0p-53;
        }

        public int nextInt(int bound) {
                return (int) Math.floorMod(nextLong(), (long) bound);
        }
}
