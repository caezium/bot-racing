package botracing.api;

// Drivers use the same fixed layout for the numbers they see.
public final class Observation {

        public static final int RAY_COUNT = 9;

        public static final int AHEAD_COUNT = 16;

        public static final int MAX_OTHERS = 7;

        public static final double RAY_MAX = 100;

        private static final double[] RAY_ANGLES_DEG = {-90, -60, -35, -15, 0, 15, 35, 60, 90};
        private static final double[] AHEAD_DISTANCES = {5, 10, 15, 20, 25, 30, 40, 50, 60, 70, 80, 100, 120, 140, 160, 200};

        public static final int TICK = 0, STARTED = 1, COUNTDOWN = 2, X = 3, Y = 4, HEADING = 5, VX = 6, VY = 7,
                        SPEED = 8, FORWARD_SPEED = 9, LATERAL_SPEED = 10, YAW_RATE = 11, LAP = 12, TOTAL_LAPS = 13,
                        NEXT_GATE = 14, LAP_PROGRESS = 15, TRACK_S = 16, TRACK_OFFSET = 17, HEADING_ERROR = 18,
                        ON_ROAD = 19, BOOST_ENERGY = 20, POSITION = 21, CAR_COUNT = 22, OTHER_COUNT = 23, ROAD_HALF_WIDTH = 24;

        // The ray, road and rival values go after the car state.
        public static final int RAYS = 32;

        public static final int AHEAD = RAYS + RAY_COUNT;

        public static final int OTHERS = AHEAD + 4 * AHEAD_COUNT;

        public static final int OTHER_FIELDS = 6;

        public static final int SIZE = OTHERS + MAX_OTHERS * OTHER_FIELDS;

        private final double[] v;

        public Observation(double[] values) {
                if (values.length != SIZE) throw new IllegalArgumentException("Observation needs " + SIZE + " values");
                v = values.clone();
        }

        public double[] toArray() { return v.clone(); }

        public double get(int index) { return v[index]; }

        public int tick() { return (int) v[TICK]; }

        public boolean started() { return v[STARTED] != 0; }

        public int countdownTicks() { return (int) v[COUNTDOWN]; }

        public int position() { return (int) v[POSITION]; }
        public int carCount() { return (int) v[CAR_COUNT]; }

        public double x() { return v[X]; }
        public double y() { return v[Y]; }

        public double heading() { return v[HEADING]; }
        public double vx() { return v[VX]; }
        public double vy() { return v[VY]; }
        public double speed() { return v[SPEED]; }

        public double forwardSpeed() { return v[FORWARD_SPEED]; }

        public double lateralSpeed() { return v[LATERAL_SPEED]; }

        public double yawRate() { return v[YAW_RATE]; }

        public int lap() { return (int) v[LAP]; }
        public int totalLaps() { return (int) v[TOTAL_LAPS]; }

        public int nextGate() { return (int) v[NEXT_GATE]; }

        public double lapProgress() { return v[LAP_PROGRESS]; }

        public double trackS() { return v[TRACK_S]; }

        public double trackOffset() { return v[TRACK_OFFSET]; }

        public double headingError() { return v[HEADING_ERROR]; }
        public boolean onRoad() { return v[ON_ROAD] != 0; }

        public double boostEnergy() { return v[BOOST_ENERGY]; }
        public double roadHalfWidth() { return v[ROAD_HALF_WIDTH]; }

        public double ray(int i) { return v[RAYS + i]; }

        public static double rayAngleDegrees(int i) { return RAY_ANGLES_DEG[i]; }

        public static double aheadDistance(int i) { return AHEAD_DISTANCES[i]; }

        public double aheadCurvature(int i) { return v[AHEAD + i]; }

        public double aheadHeading(int i) { return v[AHEAD + AHEAD_COUNT + i]; }

        public double aheadX(int i) { return v[AHEAD + 2 * AHEAD_COUNT + i]; }

        public double aheadY(int i) { return v[AHEAD + 3 * AHEAD_COUNT + i]; }

        public int otherCount() { return (int) v[OTHER_COUNT]; }

        public double otherX(int i) { return v[OTHERS + i * OTHER_FIELDS]; }

        public double otherY(int i) { return v[OTHERS + i * OTHER_FIELDS + 1]; }

        public double otherVx(int i) { return v[OTHERS + i * OTHER_FIELDS + 2]; }

        public double otherVy(int i) { return v[OTHERS + i * OTHER_FIELDS + 3]; }

        // A nearby car can still be a lap behind.
        public double otherGap(int i) { return v[OTHERS + i * OTHER_FIELDS + 4]; }
        public double otherSpeed(int i) { return v[OTHERS + i * OTHER_FIELDS + 5]; }
}
