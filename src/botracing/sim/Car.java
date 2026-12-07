package botracing.sim;

import botracing.api.Controls;

public final class Car {

        public enum Status { RUNNING, FINISHED, RETIRED, DISQUALIFIED }

        public static final double LENGTH = 4.0, WIDTH = 2.0, RADIUS = 1.3;

        // The index stays the same even when the standings change.
        final int index;
        final String name;

        double x, y, heading, vx, vy, yawRate;
        double boostEnergy = 1;
        double appliedSteer;
        boolean onRoad = true;
        boolean parked;
        Track.Projection projection;

        // Apply the new controls on the next tick.
        Controls pending = Controls.COAST;
        Controls applied = Controls.COAST;

        final LapTracker laps;
        Status status = Status.RUNNING;
        String statusReason = "";
        double finishTick = Double.NaN;

        int offRoadTicks, wallHits, contacts, resets;
        double topSpeed;
        double distanceDriven;
        double bestProgress = Double.NEGATIVE_INFINITY;
        int lastProgressTick;
        boolean resetRequested;
        boolean touchingWall;

        Car(int index, String name, Track track) {
                this.index = index;
                this.name = name;
                this.laps = new LapTracker(track);
        }

        public int index() { return index; }
        public String name() { return name; }
        public double x() { return x; }
        public double y() { return y; }
        public double heading() { return heading; }
        public double vx() { return vx; }
        public double vy() { return vy; }
        public double yawRate() { return yawRate; }
        public double speed() { return StrictMath.hypot(vx, vy); }
        public double boostEnergy() { return boostEnergy; }
        public boolean onRoad() { return onRoad; }
        public Controls applied() { return applied; }
        public Status status() { return status; }
        public String statusReason() { return statusReason; }
        // A parked car stays visible but lets rivals drive past.
        public boolean isActive() { return status == Status.RUNNING && !parked; }
        public LapTracker laps() { return laps; }
        public Track.Projection projection() { return projection; }
        public int offRoadTicks() { return offRoadTicks; }
        public int wallHits() { return wallHits; }
        public int contacts() { return contacts; }
        public int resets() { return resets; }
        public double topSpeed() { return topSpeed; }

        public double finishTick() { return finishTick; }

        public double forwardSpeed() {
                return vx * StrictMath.cos(heading) + vy * StrictMath.sin(heading);
        }

        public double lateralSpeed() {
                return -vx * StrictMath.sin(heading) + vy * StrictMath.cos(heading);
        }
}
