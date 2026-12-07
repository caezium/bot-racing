package botracing.api;

// Copy the map arrays so a driver cannot change them.
public final class TrackInfo {
        private final String name;
        private final double roadWidth;
        private final double wallDistance;
        private final double length;
        private final int gateCount;
        private final int laps;
        private final double[] xs;
        private final double[] ys;
        private final double[] headings;
        private final double[] curvatures;

        public TrackInfo(String name, double roadWidth, double wallDistance, double length, int gateCount, int laps,
                                          double[] xs, double[] ys, double[] headings, double[] curvatures) {
                this.name = name;
                this.roadWidth = roadWidth;
                this.wallDistance = wallDistance;
                this.length = length;
                this.gateCount = gateCount;
                this.laps = laps;
                this.xs = xs.clone();
                this.ys = ys.clone();
                this.headings = headings.clone();
                this.curvatures = curvatures.clone();
        }

        public String name() { return name; }

        public double roadWidth() { return roadWidth; }

        public double wallDistance() { return wallDistance; }

        public double length() { return length; }

        public int gateCount() { return gateCount; }

        public int laps() { return laps; }

        public int sampleCount() { return xs.length; }

        public double sampleSpacing() { return length / xs.length; }

        public double x(int i) { return xs[Math.floorMod(i, xs.length)]; }

        public double y(int i) { return ys[Math.floorMod(i, ys.length)]; }

        public double heading(int i) { return headings[Math.floorMod(i, headings.length)]; }

        // Tighter bends have a larger curvature.
        public double curvature(int i) { return curvatures[Math.floorMod(i, curvatures.length)]; }

        public double[] xs() { return xs.clone(); }

        public double[] ys() { return ys.clone(); }

        public double[] headings() { return headings.clone(); }

        public double[] curvatures() { return curvatures.clone(); }
}
