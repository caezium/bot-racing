# Bot Racing

I built Bot Racing for my **AP Computer Science A (AP CSA)** project. It’s a top-down Java 17 racing game where you drive against AI-written rival programs. Different AI models write and revise their own Java `Driver` classes before the race, and you can either race them yourself or spectate how each model drives.

Built with standard Java 17 only (no external libraries): Swing / Java2D for the UI, `javax.tools` to compile generated drivers, and `java.net.http` for the optional training loop. The game itself runs **100% offline**.

[Watch the 12-car race (MP4, 53 seconds, 6.9 MB)](media/bot-racing.mp4) · Follow Luca Moretti (Astra 6.3) for a full lap of Quarry Hairpins, with a look at his sensors and controls mid-race.

[![Luca Moretti and Elias Hart side by side on the run to the finish at Quarry Hairpins](media/race.png)](media/bot-racing.mp4)

## How to Play

- **macOS:** With Java 17 installed, double-click `Play Bot Racing.command`.
- **From source:** Run `./run.sh` with a JDK 17 or newer in a Bash shell.
- **From a Java IDE:** Set `src/` as the source root, `resources/` as the resource root, and run `botracing.game.Main`.

### Setup Screen
- **Enter** — open setup from the title screen / start the race
- **Left / Right** — choose one of the 3 circuits (`Harbor Loop`, `Pine Esses`, `Quarry Hairpins`)
- **Up / Down** — scroll through all 26 rivals
- **Space** — select or deselect up to 11 rivals for a 12-car grid
- **`-` / `+`** — set lap count (1 to 10 laps)

### Racing & Spectating Controls
| Key | Action |
|---|---|
| `W` / `Up` | Throttle |
| `S` / `Down` | Brake (reverse when stopped) |
| `A` / `D` or `Left` / `Right` | Steer |
| `Space` / `Shift` | Boost (recharges slowly) |
| `F3` / `T` | Toggle sensors and driver outputs for the car in view. The yellow ray points forward, white dots show the road centre ahead, and orange brackets replace name tags for nearby rivals. A reading of 100 m+ means no edge was detected within range. |
| `C` | Switch camera (north-up / follow-heading) |
| `V` | Toggle spectate mode (parks your car and follows a rival) |
| `[` / `]` | Switch which rival you are spectating |
| `R` | Reset car onto the track |
| `Esc` / `P` | Pause (`Enter` restarts, `Q` returns to setup) |
| Results: `Enter` / `S` / `Esc` | Race again / back to setup / title screen |
| Results: Left / Right | Scroll through lap times when the full race doesn’t fit. |

![Luca’s nine distance rays, road samples, nearby rivals and control inputs](media/telemetry.png)

The yellow ray reaches the road edge 44 metres ahead of Luca. The orange brackets mark nearby cars, and the panel on the left shows his steering and pedal inputs for the next tick.

## The 26 Rivals

Every racer — including the human player (`KeyboardDriver`) — implements the exact same `Driver` interface:

- **2 Reference Drivers (written by Claude):**
  - **Alex Nolan** (`RacingLineDriver`) — plans and follows a speed-limited racing line.
  - **Emma Chen** (`CenterlineDriver`) — follows the track centerline at a steady pace.
- **24 AI-Trained Rivals (written and revised by 5 GPT models and 3 Gemini models):**
  - **Ana Duarte** (Gemini 4 Hydrogen) defends the inside of corners, **Felix Bauer** (Gemini 4 Neon) favours smooth steering, and **Rina Sato** (Gemini 4 Carbon) brakes late and looks for places to pass.
  - **Lena Vogt** (Gemini 4 Neon) and **Oscar Bennett** (Gemini 4 Carbon) are all-rounders trained to balance corner speed, overtaking and clean finishes.
  - **Iris Navarro** (GPT-6 Astra) and **Elias Hart** (GPT-6.2 Astra) are all-rounders who use side rays to check for space before overtaking.
  - **Luca Moretti** (GPT-6.3 Astra) uses side rays to check passing room and predicts rival positions 0.24 seconds ahead.
  - 4 personas (**Smooth**, **Aggressive**, **Defender**, **Rookie**) trained across **GPT-6.2 Astra**, **GPT-6.2 Sol**, **GPT-6.1 Sol**, and **GPT-6 Astra**, each with their name, model and driving style shown in setup and the live standings.

## How It Works

### 1. The Driver Contract (`botracing.api`)
```java
public interface Driver {
    void init(TrackInfo map);          // called once before the race
    Controls decide(Observation obs);  // called every tick (60 Hz)
}
```
- **`Observation`** — a fixed 147-element `double[]` with named getters: own car state (position, heading, velocity, speed, yaw rate, lap, gate, progress, offset, boost), **9 distance rays** to the road edges (-90° to +90°), **16 road-ahead samples** (5 m to 200 m: curvature, heading, forward/sideways offset), and up to **7 nearby rivals** (relative position, relative velocity, speed, race gap).
- **`Controls`** — throttle, brake, boost in `[0, 1]`, steering in `[-1, 1]`. Any `null`, `NaN`, `Infinity`, out-of-range value, or thrown exception immediately disqualifies that driver.
- Decisions apply one tick later; during the 3-second countdown, drivers are called but controls are ignored.

### 2. Deterministic Physics & Tracks (`botracing.sim`)
- **`Race.stepRace()`** advances the simulation in fixed `1/60 s` steps using `StrictMath`, so frame rate never changes race outcomes.
- **Grip & sliding (`CarPhysics`):** each tick, tire grip removes a capped amount of sideways velocity (higher on asphalt, 45% on grass). If turning creates more sideways speed than grip can clear in one tick, the car slides.
- **Tracks (`Track`):** 3 circuits in `resources/tracks/*.track`, built from control points using Catmull-Rom splines and resampled every metre, with 12 ordered lap gates so shortcuts don't count as laps.
- **Standings:** finished cars (by finish time) always rank ahead of still-running cars (by race distance), followed by retired and disqualified cars.

### 3. Rendering & Telemetry (`botracing.game`)
- `TrackRenderer` pre-renders the road layers (walls, runoff, edges, asphalt) once into a `BufferedImage` so each frame can draw it fast.
- `RaceScreen` applies the camera transform (7.5 px/m, smoothed and optionally rotated), interpolates car positions between the last two physics ticks for smooth motion, draws optional sensor markers from the selected driver’s observation, and restores the screen transform before drawing the HUD and minimap.

### 4. Offline Driver Training & Validation (`botracing.sandbox`, `botracing.gym`, `botracing.train`)
Before a model-written driver is added to `drivers/`, it must pass `ValidationGate`:
- Static source and bytecode scans (only `botracing.api.*` and `java.util.*`, no I/O, networking, reflection, threads, randomness, or mutable static state).
- Timing limits (`init` ≤ 1000 ms, average `decide` ≤ 2 ms, max ≤ 50 ms).
- Full replay determinism check (exact 64-bit state fingerprint match on every tick across fresh runs) and a race against both baselines without disqualification.

## Project Layout

```text
src/botracing/api        Driver, Observation, Controls, TrackInfo
src/botracing/sim        Race, CarPhysics, Track, LapTracker, Sensors, DriverSlot
src/botracing/drivers    CenterlineDriver, RacingLineDriver, DriverRegistry
src/botracing/sandbox    SourceScanner, BytecodeScanner, DriverCompiler
src/botracing/gym        Gym, GymRunner, ValidationGate, Telemetry, Feedback
src/botracing/train      Trainer, Persona, PromptBuilder, OpenAIResponsesClient, MockModelClient
src/botracing/game       Main, GameApp, Title/Setup/Race/Results screens, TrackRenderer, KeyboardDriver
resources/               tracks/*.track, driver-guide.md
drivers/                 24 validated AI-written rival programs and compiled classes
```
