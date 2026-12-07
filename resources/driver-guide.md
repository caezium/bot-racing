# Bot Racing driver guide

You write one Java 17 class that drives a car in a deterministic 2D top-down racing simulator.

## The contract

```java
package botracing.api;
public interface Driver {
    void init(TrackInfo map);          // once per race, before the countdown
    Controls decide(Observation obs);  // once per tick, 60 ticks per simulated second
}
```

- A fresh instance of your class is created for every race. Keep state in instance fields.
- `decide` sees the state at tick t; the controls you return are applied on tick t+1.
- The race starts with a 180-tick countdown: `decide` is called but controls are ignored (`obs.started()` is false).
- Return `new Controls(throttle, brake, steering, boost)`:
  - throttle, brake, boost in [0, 1]; steering in [-1, 1], negative = left, positive = right.
  - Returning null, NaN, infinity or any value outside its range **disqualifies the car for the whole race**. Nothing is clipped for you. Clamp every value yourself, on every code path.
  - Throwing any exception also disqualifies the car.

## Coordinates and units

Metres, seconds, radians, m/s. World x grows right, **y grows down** (screen coordinates), so a positive heading change is a right (clockwise) turn. Heading 0 points along +x.

"Car frame" values: **x = forward, y = right** of your car.

## Observation (fixed size; all methods return numbers)

Race: `tick()`, `started()`, `countdownTicks()`, `position()` (1-based), `carCount()`.

Own car: `x() y() heading() vx() vy() speed() forwardSpeed() lateralSpeed()` (right +, sliding), `yawRate()` (right +), `lap()` (completed), `totalLaps()`, `nextGate()`, `lapProgress()` (0..1), `trackS()` (metres along the centerline, 0..length), `trackOffset()` (metres from the centerline, right +; road edge at +-`roadHalfWidth()`), `headingError()` (car heading minus track direction, right +), `onRoad()`, `boostEnergy()` (0..1).

Rays: `ray(i)` for i in 0..8 = distance (max 100 m) from the car to the first road-edge line at angle `Observation.rayAngleDegrees(i)` = -90, -60, -35, -15, 0, 15, 35, 60, 90 degrees from the nose (negative = left).

Road ahead: 16 centerline samples at `Observation.aheadDistance(i)` = 5, 10, 15, 20, 25, 30, 40, 50, 60, 70, 80, 100, 120, 140, 160, 200 m ahead of your closest centerline point: `aheadCurvature(i)` (1/m, right bend +, radius = 1/|k|), `aheadHeading(i)` (track direction there minus your heading), `aheadX(i)`, `aheadY(i)` (that centerline point in your car frame).

Other cars (nearest first, up to 7): `otherCount()`, and for i < otherCount(): `otherX(i) otherY(i)` (car frame), `otherVx(i) otherVy(i)` (their velocity minus yours, car frame), `otherGap(i)` (race distance, + = they are ahead in the race), `otherSpeed(i)`. You never see their controls or memory.

## TrackInfo (in init)

`name() roadWidth() wallDistance() length() gateCount() laps() sampleCount() sampleSpacing()` and per centerline sample i (about 1 m apart, wraps around, sample 0 is on the start/finish line): `x(i) y(i) heading(i) curvature(i)`. Arrays: `xs() ys() headings() curvatures()` (copies). The right-hand normal at sample i is `(-sin(heading), cos(heading))`.

## Physics (exact constants)

Arcade model, fixed step dt = 1/60 s.
- Engine 15 m/s^2 x throttle; boost adds 9 m/s^2 x boost while `boostEnergy() > 0` (drains 0.45/s at full boost, regains 0.07/s when not boosting).
- Brake 30 m/s^2 x brake. Holding brake (with throttle < 0.05) when nearly stopped reverses slowly (max 7 m/s).
- Drag 0.0071 x v^2 plus 0.4 m/s^2 rolling. Top speed about 46 m/s, about 56 m/s with boost.
- Steering input is smoothed toward your value at 8 units/s. Yaw rate target = steer x min(|u|/5.5, 2.6, 1.12 x grip / max(|u|, 1)) where u = forward speed; actual yaw follows it quickly (rate 14/s).
- Grip: sideways velocity is removed at up to 23 m/s^2 on asphalt. Off the road (|trackOffset| > roadHalfWidth) grip is 0.45x and extra drag 0.55 x u applies. Steady corner speed is about sqrt(23 x radius); turning harder than grip makes the car slide (a drift) and scrub speed.
- Walls are at `wallDistance()` (road half width + 6 m) from the centerline. Hitting one keeps you racing but scrubs speed.
- Cars are circles of radius 1.3 m. In a contact the car behind loses 5% speed, the car in front 1%, both 3% when level.

## Laps and limits

Each lap has 12 gates that must be crossed in order (gate 0 is the line); position alone never counts. A lap attempt longer than 7200 ticks (120 s) retires the car; so does 1800 ticks without progress.

## Validation (your code must pass to race)

- Source rules: no `package` line; imports only `botracing.api.*` and `java.util.*` (not concurrent/Random). No I/O, network, reflection, threads, `System`, clocks, randomness, `native`. No static mutable state: no non-final static fields, no static arrays or collections (use instance fields; `static final` numbers are fine).
- Start-up: `init` within 1000 ms on every track.
- Suite: solo, every track x seeds 1 and 2, one lap. No disqualification. Decisions must average at most 2 ms and never exceed 50 ms.
- Replay: every run is repeated from tick 1 with a fresh instance and must match exactly, tick for tick. So be deterministic (no identity hash codes, no iteration over HashSet/HashMap of objects without stable hashes).
- One short race against two other cars must also run without disqualification.

Use `StrictMath` (or `Math`) freely. Precomputing in `init` (e.g. a racing line and a speed profile) is encouraged.

## Minimal example

```java
import botracing.api.*;

public class ExampleDriver implements Driver {
    public void init(TrackInfo map) { }

    public Controls decide(Observation obs) {
        double speed = Math.max(0, obs.forwardSpeed());
        int target = 0;
        for (int i = 0; i < Observation.AHEAD_COUNT; i++)
            if (Observation.aheadDistance(i) <= 7 + speed * 0.45) target = i;
        double steer = clamp(Math.atan2(obs.aheadY(target), obs.aheadX(target)) * 2.2, -1, 1);
        double safe = 34;
        for (int i = 0; i < Observation.AHEAD_COUNT; i++) {
            double corner = Math.sqrt(15 / Math.max(Math.abs(obs.aheadCurvature(i)), 1e-4));
            safe = Math.min(safe, Math.sqrt(corner * corner + 2 * 16 * Observation.aheadDistance(i)));
        }
        double throttle = speed < safe ? clamp((safe - speed) / 3, 0, 1) : 0;
        double brake = speed > safe + 1.5 ? clamp((speed - safe) / 5, 0, 1) : 0;
        return new Controls(throttle, brake, steer, 0);
    }

    private static double clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
}
```

This example averages about 34-44 s per lap. A planned racing line with a braking-aware speed profile reaches about 27-38 s.
