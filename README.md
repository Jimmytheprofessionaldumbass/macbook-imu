# MacBook IMU — live motion readout

A native macOS app that reads the MacBook's **undocumented Bosch BMI286 IMU**
(3-axis accelerometer + gyroscope) and shows its orientation live.

Built 2026-11-29 on `Mac14,2` (MacBook Air M2, macOS 26.x).

```
cd ~/.openclaw/workspace/projects/macimu-live
./build.sh
open -g build/MacIMULive.app     # -g = don't steal focus
```

Headless check (no window, 4 s, prints readings and exits):

```
./build/MacIMULive.app/Contents/MacOS/MacIMULive --selftest
```

## What it shows

| Pane | Contents |
|---|---|
| Left | 3D box drawn from the attitude quaternion. Green = gravity, cyan = device +z, orange = hinge edge. |
| Centre | Accelerometer (g), gyroscope (°/s), bias estimate, orientation (roll/pitch/yaw, quaternion, gravity direction), sensor state, temperature, sample counts. |
| Right | Scrolling strip chart: `|accel|` (0–2 g) and `|gyro|` (0–180 °/s). |

The 3D pane draws the **actual machine**: base slab, hinged lid, display panel, hinge
axis, and a gravity arrow, on a world grid. Two camera modes:

- **World** — camera fixed to the desk. The laptop moves and tilts against a fixed
  reference, which is what you want when checking that the reading is *true*.
- **Device** — camera bolted to the laptop. The world swings around it, which keeps the
  shape readable at any attitude.
- **Display** — camera bolted to the screen panel, so the panel is the origin and the
  rest of the machine swings around it.

### Displacement (ZUPT odometry)

The accelerometer is integrated into displacement, but **only while the device is
actually moving**. When it is still, velocity is clamped to zero and the origin is
re-anchored (`Odometry.swift`).

Why that matters: double integration drifts as t², so an unbounded integrator would
run away. Gating it means each motion burst starts from a known-zero state and error
never compounds. The laptop moving across a desk becomes a series of "moved 12 cm"
gestures instead of one ever-drifting track.

**A trap worth knowing:** stillness cannot be detected with `|a| ≈ 1 g`. A horizontal
push is perpendicular to gravity, so 0.12 g sideways only moves `|a|` from 1.000 to
1.007 g — completely invisible to that test. The working signal is the **residual after
gravity is removed** (~0.2 m/s² threshold) plus a near-zero gyro.

Verified offline on synthetic input: a 0.12 g push for 0.5 s registers **9.4 cm**,
peaks at 14.7 cm, then re-anchors to exactly 0; 90 °/s of pure rotation produces no
translation at all.

### The model moves

Displacement from the odometry is applied to the rendered model in world space:

- **World** mode — the camera sits on the desk, so the laptop **slides across a fixed
  grid**. This is where movement is actually visible.
- **Device / Display** modes — the camera travels with the machine, so the *world* moves
  instead and the laptop stays put (which keeps it readable while it moves).

So a push followed by a pause shows the laptop displaced on the grid, holding there,
and only returning to the origin after a sustained 5 s rest.

### Display pose

The panel's position is computed as an exact rigid-body transform
`world = R(attitude) · base`, and shown as centre, normal, lean, facing yaw and
hinge→centre distance.

**Read the caveat honestly:** this is the pose in the **anchor frame** — the device's
attitude when the filter was seeded (launch / Recalibrate). It is exact, but it is not a
global position: if you *translate* the laptop the numbers don't change, because we
don't yet know displacement. Closing that gap is issue #1.

Buttons in the header: **Recalibrate** (re-zero attitude and re-measure gyro bias) and **Quit**.

## How it works

CoreMotion's `CMMotionManager` is `API_UNAVAILABLE(macos)`, so there is no public
API. The IMU sits on the always-on processor's sensor hub and is published as
vendor HID devices:

| Sensor | Usage page | Usage | Transport |
|---|---|---|---|
| accelerometer | `0xFF00` | `3` | `SPU` |
| gyroscope | `0xFF00` | `9` | `SPU` |

The transport must be matched too — the internal keyboard and trackpad also
expose page `0xFF00` usage `3`, over SPI.

Reports are 22 bytes, little-endian:

```
0..3   u32 sample counter
4..5   zero
6..17  i32 x, y, z   (fixed point × 65536)
18..21 i32 temperature (°C × 65536)
```

Divide by 65536 for g (accel) / °/s (gyro) / °C.

The sensors idle until their `AppleSPUHIDDriver` is told to stream:

```
SensorPropertyReportingState = 1
SensorPropertyPowerState      = 1
ReportInterval                = microseconds
```

Setting `ReportInterval` back to 0 is what actually stops the stream. The app
does that on quit, so the sensors are not left running.

Orientation comes from a **Mahony AHRS** complementary filter: the gyro is
integrated, and the accelerometer's gravity vector pulls roll and pitch back to
absolute. Yaw is not observable from gravity, so it is gyro-integrated and drifts
slowly — that is a property of a 6-axis IMU with no magnetometer, not a bug.

### Measured on this machine

| | Value |
|---|---|
| accel rate | 200 Hz |
| gyro rate | 100 Hz |
| flat on desk | `(0.007, 0.02, -0.99)` g, `|a|` = 0.99 g |
| resting gyro bias | ≈ `(0.05, 0.55, -0.13)` °/s |
| IMU temperature | 39–44 °C |
| root required | **no** |

## Layout

```
Sources/IMU.swift           sensor plumbing, Mahony filter, quaternion math
Sources/ContentView.swift   SwiftUI dashboard (3D box, readouts, strip chart)
Sources/MacIMULiveApp.swift entry point, --selftest, window setup
build.sh                    compiles to build/MacIMULive.app
```

No dependencies. Swift 6 toolchain, target `arm64-apple-macos13.0`.

## Prior art

The hardware path was reverse-engineered by others; this app reuses the findings
and re-verified them here. Useful references:

- `olvvier/apple-silicon-accelerometer` (MIT) — original Python work
- `junwatu/macimu` (MIT) — Swift port, Mahony AHRS implementation
- `section9-lab/AppleSPUAccelerometer` — Swift package, event/tap detection
- `photon-cat/gyro-instruments-mac` — per-sensor detail, `sensors.md` is excellent

## Gotchas found while building

- **`/tmp` is wiped on reboot.** Build artefacts and screenshots there disappear.
- **Swift 6 SDK:** `CFRelease` is unavailable (ARC-managed), CF objects cannot be
  `as?`-cast to `CFNumber`, and `kCFRunLoopDefaultMode` is optional. Use
  `CFRunLoopMode.defaultMode.rawValue` and `unsafeBitCast`/direct bridging.
- **`NSColor.secondarySystemBackground` is UIKit**, not AppKit. macOS names are
  `controlBackgroundColor`, `textBackgroundColor`, `separatorColor`.
- **LaunchServices restores a minimized window** if the app was ever quit while
  minimized, which makes the window invisible on next launch. The app now deletes
  its saved-state directory in `init()`. Deleting `NSApp.windows` state from
  `applicationDidFinishLaunching` breaks SwiftUI window creation — do it in `init()`.
- **`open -g`** launches without stealing focus (Jimmy's rule: never steal focus).

## Ideas backlog

Tracked as GitHub issues in this repo — one issue per idea, labelled
`idea` / `feasible` / `hard-stretch` / `research`.

| # | Idea | Difficulty |
|---|---|---|
| 1 | Spatial framework: model the MacBook in 3D, track where the display is | hard-stretch |
| 2 | Gyro mouse steering for FPS / driving games | feasible |
| 3 | Auto-rotate the display from orientation ("iPad mode") | feasible |
| 4 | Tilt-to-scroll / tilt-to-pan | feasible |
| 5 | Tap / knock detection for shortcuts | feasible |
| 6 | Infer physical context: desk vs lap vs bag | research |
| 7 | Heartbeat via ballistocardiography | research |
| 8 | Impact / screen-shake logger | feasible |
| 9 | Fuse the measured filter constants into the app | research |

---

## Older idea sketch (kept for detail)

- **Gyro → mouse steering** for FPS / driving games (Asphalt-style). Gyro yaw rate
  maps to mouse delta; needs a sensitivity curve and a dead zone, plus a way to
  synthesise mouse events (CGEvent).
- **Auto-rotate the display** from the orientation: `displayplacer` or
  `CGDisplaySetDisplayMode` driven by roll/pitch thresholds — "act like an iPad".
- **Tilt-scroll / tilt-pan** for maps and long pages.
- **Lift/lap detection**: "on desk" vs "on lap" vs "in bag" from accel variance.
- **Physical knock/tap events** (single/double tap) — `AppleSPUAccelerometer` already
  has the detection algorithms.
- **Heartbeat** via ballistocardiography from the accelerometer (see the
  `ballistocardiography-Macbook-sensor-based-heartbeat` project).
- **Screen-shake / impact logger** — record shocks, useful for warranty evidence.
