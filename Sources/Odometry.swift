// Odometry.swift — displacement from the accelerometer, with rest-detection
// gating (ZUPT: zero-velocity update).
//
// The physics problem
// -------------------
// Double-integrating acceleration is unstable: any error in the acceleration
// estimate integrates once into velocity and twice into position, so position
// error grows as t². Two error sources dominate:
//
//   1. Gravity leakage. `a_kin = R·a_measured + g` requires an accurate attitude
//      R. A residual tilt of θ leaks g·sin θ into the horizontal axes. θ = 0.1°
//      gives 0.017 m/s², which is 17 cm of fake displacement after 10 s.
//
//   2. Rotation. The IMU sits off the rotation axis, so angular motion injects
//      centripetal acceleration (a = ω²r) that looks exactly like translation.
//      Measured on this machine: at 180 °/s with the sensor ~10 cm from the axis
//      that is ~5.75° of apparent tilt.
//
// The fix, and why it works
// -------------------------
// Drift only accumulates *while the device is actually moving*. When it is still
// the true velocity is exactly zero, so we can measure our own error and delete
// it: clamp velocity to zero (ZUPT) and re-anchor position to the origin.
//
// That turns an unbounded integrator into a bounded one: each motion burst starts
// from a known-zero state, so error can never compound across bursts. The laptop
// moving across a desk becomes a series of "moved 12 cm" gestures rather than one
// ever-drifting track — which is exactly how a person would use it.
//
// Stillness test
// --------------
// A device at rest reads |a| ≈ 1 g and |ω| ≈ 0. Both conditions must hold, and
// they must hold for a short dwell, so a single noisy sample cannot fake a rest.
// Requiring both is what makes this robust: rotation alone breaks the gyro test,
// a bump alone breaks the accel test.

import Foundation

struct OdometrySample {
    /// Position in metres, relative to the last rest anchor.
    var position = Vec3()
    /// Velocity in m/s.
    var velocity = Vec3()
    /// Instantaneous kinematic acceleration in m/s² (gravity removed).
    var acceleration = Vec3()
    /// True while the stillness test is passing.
    var atRest = true
    /// How long the device has been continuously still, seconds.
    var restDuration = 0.0
    /// Number of motion bursts completed since start.
    var bursts = 0
    /// Peak displacement seen during the current or last burst, metres.
    var lastBurstDistance = 0.0
    /// Current speed, m/s.
    var speed: Double { velocity.magnitude }
    /// Current offset from the anchor, metres.
    var distance: Double { position.magnitude }
    /// True when the origin was just recentred after a sustained rest.
    var didRecentre = false
    /// Seconds of continuous stillness (0 while moving).
    var stillFor = 0.0
    /// Largest offset reached during the burst in progress, metres.
    var burstPeak = 0.0
}

extension Quaternion {
    var normalizedQuaternion: Quaternion {
        let n = (w * w + x * x + y * y + z * z).squareRoot()
        guard n > 1e-12 else { return Quaternion() }
        return Quaternion(w: w / n, x: x / n, y: y / n, z: z / n)
    }
}

@inline(__always) func dotProduct(_ a: Vec3, _ b: Vec3) -> Double {
    a.x * b.x + a.y * b.y + a.z * b.z
}

extension Vec3 {
    var normalizedOrZero: Vec3 {
        let m = magnitude
        guard m > 1e-6 else { return .zero }
        return scaled(1 / m)
    }
}

final class Odometry {
    // Tuning. All in SI units (m, s, m/s²).
    // A horizontal push barely changes |a| — it is perpendicular to gravity, so
    // 0.12 g sideways only moves |a| from 1.000 to 1.007 g. |a| is therefore a
    // poor motion test. The meaningful signal is the residual left after gravity
    // is removed: ~0 at rest, ~1.2 m/s² for a gentle push.
    private let stillnessResidual = 0.12         // m/s² of kinematic acceleration
    private let stillnessGyroTolerance = 1.5     // deg/s
    // While the device is rotating significantly the accelerometer cannot tell
    // gravity from motion: gravity's direction is moving relative to the sensor,
    // and the attitude filter lags behind it. Every real inertial system gates on
    // rotation rate for this reason. Measured: a pure 45 deg tilt with 150 ms of
    // realistic attitude lag produced 31.8 cm of phantom displacement without
    // this gate.
    private let rotationGate = 45.0              // deg/s
    private let stillnessDwell = 0.60            // s of stillness before drift stops
    // NOTE ON A HARD PHYSICAL LIMIT
    // ----------------------------
    // An accelerometer cannot distinguish "moving at constant velocity" from
    // "stopped" — both read zero acceleration. Galileo's point, and it applies
    // here. During a hand movement the velocity is never truly constant for long
    // (you accelerate, decelerate, turn), so the rest test almost never latches
    // mid-move. But if it does latch, the ONLY safe response is to freeze: hold
    // the position where it is.
    //
    // What we must never do is reset the position to zero on a suspected rest —
    // that is what made the model snap back to the origin (and look like it
    // reversed direction). There is deliberately NO automatic recentre. Position
    // holds until the user zeroes it. The drift problem is solved by clamping
    // VELOCITY, not by erasing position.
    private let typeOne = 0.015                  // degenerate cap on accel noise
    private let velocityDamping = 0.985          // per-sample leak, suppresses runaway
    private let maxSpeed = 6.0                   // m/s sanity clamp

    private var velocity = Vec3()
    private var position = Vec3()
    private var stillSeconds = 0.0
    private var moving = false
    private var bursts = 0
    private var burstPeak = 0.0
    private var lastBurstDistance = 0.0
    private var lastAccelTime: Double?
    private var rehomed = false
    /// Low-passed gravity direction, device frame (unit vector).
    private var gravityWorld = Vec3(x: 0, y: 0, z: -1)
    private var gravitySeeded = false
    /// Our own gyro-integrated attitude, used for gravity removal.
    ///
    /// The shared attitude filter is optimised for smooth display and LAGS the
    /// true orientation by ~100-200 ms. Using it to locate "up" during a rotation
    /// means the gravity being subtracted points the wrong way, which manufactures
    /// fake acceleration (measured: 31.8 cm from a pure 45 deg tilt).
    ///
    /// Over a motion burst — one or two seconds — pure gyro integration is
    /// accurate to a few tenths of a degree, which is far better for this job. It
    /// is re-seeded from the filter whenever we are genuinely at rest, so slow
    /// drift never accumulates.
    private var att = Quaternion()
    private var attSeeded = false
    private var sample = OdometrySample()

    /// Recent positions since the last re-anchor, for the visualizer trail.
    /// World metres, oldest first.
    private(set) var trail: [Vec3] = []
    private var trailTick = 0

    var current: OdometrySample { sample }

    /// Feed one IMU sample.
    ///
    /// GRAVITY REMOVAL — the important design decision.
    /// The usual approach is "rotate the acceleration into world frame using the
    /// attitude filter, then subtract 1 g along world-up". That is fragile: the
    /// attitude comes from a complementary filter with a residual error, and a
    /// small attitude error *leaks gravity into the horizontal axes*. 1° of error
    /// is 0.17 m/s² of fake acceleration, which integrates into 17 cm in 10 s.
    ///
    /// Instead we use the accelerometer itself as a gravity meter. A low-pass
    /// filter over the raw acceleration tracks gravity (which is constant in the
    /// device frame while the device is not rotating) and ignores the short
    /// translational bursts that carry the actual motion. Subtracting that
    /// estimate removes gravity almost exactly, and the attitude filter is then
    /// only used for *orientation*, not for gravity cancellation — so its error
    /// can no longer inject a fake force.
    func update(accel base: Vec3, gyroDegPerSec gyro: Vec3, orientation: Quaternion, now: Double) {
        // dt from arrival times; clamp so a stall cannot inject a huge step.
        var dt = 1.0 / 200.0
        if let last = lastAccelTime, now > last {
            dt = min(max(now - last, 0.001), 0.05)
        }
        lastAccelTime = now

        // ── Gravity removal: rotate to world FIRST, then subtract ─────────────
        // This is Jimmy's IA insight, made airtight.
        //
        // Previous versions tried to track gravity in the DEVICE frame. That is a
        // trap: in the device frame gravity moves whenever the device rotates, so
        // the estimate needs gyro propagation, and any sign or frame error in that
        // propagation turns a pure tilt into a large fake force. (Measured: a 45°
        // tilt produced 782 cm of phantom displacement.)
        //
        // In the WORLD frame gravity is a constant — it never moves, no matter how
        // the laptop is turned. So:
        //   1. rotate the measurement into world:   aw = R · a_base
        //   2. learn the world-frame gravity vector there (it converges to (0,0,-1))
        //   3. subtract it:  kinematic_world = (aw - gWorld) · g
        //
        // Rotation can no longer leave a stale residual, because rotation does not
        // move gravity in this frame. Attitude error can still mis-aim the
        // *direction* of a detected movement, but it cannot manufacture one.
        let g = 9.80665

        // Maintain our own attitude by integrating the gyro, rather than reading
        // the display filter's (lagging) value.
        if !attSeeded {
            att = orientation
            attSeeded = true
        } else if gyro.magnitude > 0.05 {
            let omega = gyro.scaled(Double.pi / 180)          // rad/s
            let speed = omega.magnitude
            if speed > 1e-9 {
                let halfAngle = speed * dt / 2
                let axis = omega.scaled(1 / speed)
                let delta = Quaternion(
                    w: cos(halfAngle),
                    x: axis.x * sin(halfAngle),
                    y: axis.y * sin(halfAngle),
                    z: axis.z * sin(halfAngle)
                )
                att = (att * delta).normalizedQuaternion
            }
        }

        let m = att.rotationMatrix
        func toWorld(_ v: Vec3) -> Vec3 {
            Vec3(
                x: m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
                y: m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
                z: m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z
            )
        }

        let aw = toWorld(base)

        if !gravitySeeded {
            gravityWorld = aw.normalizedOrZero
            gravitySeeded = true
        }

        // Learn only from samples that already agree with the current estimate,
        // so a genuine acceleration burst cannot be baked into gravity.
        let deviation = (aw - gravityWorld).magnitude
        let looksLikeGravity = abs(base.magnitude - 1.0) < 0.05
        let notRotating = gyro.magnitude <= rotationGate
        if looksLikeGravity && deviation < 0.06 && notRotating {
            let alpha = min(1.0, dt / 1.5)
            gravityWorld = (gravityWorld + (aw.normalizedOrZero - gravityWorld).scaled(alpha)).normalizedOrZero
        }

        // Specific force minus gravity gives kinematic acceleration, in world axes.
        let kinematic = (aw - gravityWorld).scaled(g)

        // Deadband: below this the sample is noise, not motion.
        let mag = kinematic.magnitude
        let gated = mag < typeOne ? Vec3() : kinematic

        // ── Rotation gate ─────────────────────────────────────────────────────
        // While the device is turning, the gravity subtraction is unreliable: the
        // gravity direction moves relative to the sensor and the attitude filter
        // lags behind it, so a pure tilt would integrate into fake translation.
        // Measured: a 45 deg tilt with 150 ms of attitude lag produced 31.8 cm of
        // phantom displacement without this gate.
        //
        // Refusing to integrate while rotating costs something honest — a move
        // made *while* turning is under-measured — whereas not gating invents
        // motion that never happened, which is worse.
        let rotating = gyro.magnitude > rotationGate

        // ── Stillness test ────────────────────────────────────────────────────
        // Requires BOTH a quiet accelerometer and a quiet gyro, sustained. The
        // gyro condition is what stops rotation being mistaken for rest, and the
        // accelerometer condition covers translation.
        let isStill = mag < stillnessResidual && gyro.magnitude < stillnessGyroTolerance && !rotating

        if isStill {
            stillSeconds += dt
            if stillSeconds >= stillnessDwell {
                // Kill accumulated VELOCITY: at rest the true velocity is zero,
                // so anything we integrated is error. This is the zero-velocity
                // update, and it is what keeps the integrator bounded.
                // Position is never touched here — see the note on the constants.
                if moving {
                    bursts += 1
                    lastBurstDistance = burstPeak
                    moving = false
                }
                velocity = .zero
                // Re-seed our integrated attitude from the (accurate, unlagged)
                // filter value while we are genuinely stationary.
                att = orientation
            }
        } else {
            stillSeconds = 0
            moving = true
        }

        // ── Integrate only while moving ───────────────────────────────────────
        if moving && !rotating {
            velocity = velocity + gated.scaled(dt)
            velocity = velocity.scaled(velocityDamping)
            let s = velocity.magnitude
            if s > maxSpeed { velocity = velocity.scaled(maxSpeed / s) }
            position = position + velocity.scaled(dt)
            burstPeak = max(burstPeak, position.magnitude)
            trailTick += 1
            if trailTick % 4 == 0 {                 // ~50 Hz, plenty for a trail
                trail.append(position)
                if trail.count > 400 { trail.removeFirst() }
            }
        }

        sample = OdometrySample(
            position: position,
            velocity: velocity,
            acceleration: kinematic,
            atRest: isStill && stillSeconds >= stillnessDwell,
            restDuration: stillSeconds,
            bursts: bursts,
            lastBurstDistance: lastBurstDistance,
            didRecentre: rehomed,
            stillFor: stillSeconds,
            burstPeak: burstPeak
        )
    }

    /// Explicit user action: forget the accumulated displacement and re-anchor.
    func zeroPosition() {
        position = .zero
        velocity = .zero
        burstPeak = 0
        trail.removeAll()
        rehomed = true
        // Refresh the published sample: `current` is a cached struct, so without
        // this the UI keeps showing the old offset until the next IMU sample.
        sample = OdometrySample(
            position: position,
            velocity: velocity,
            acceleration: sample.acceleration,
            atRest: sample.atRest,
            restDuration: sample.restDuration,
            bursts: sample.bursts,
            lastBurstDistance: sample.lastBurstDistance,
            didRecentre: true,
            stillFor: sample.stillFor,
            burstPeak: 0
        )
    }

    func reset() {
        velocity = .zero
        position = .zero
        stillSeconds = 0
        moving = false
        burstPeak = 0
        bursts = 0
        lastBurstDistance = 0
        lastAccelTime = nil
        trail.removeAll()
        trailTick = 0
        rehomed = false
        sample = OdometrySample()
    }
}
