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
}

final class Odometry {
    // Tuning. All in SI units (m, s, m/s²).
    // A horizontal push barely changes |a| — it is perpendicular to gravity, so
    // 0.12 g sideways only moves |a| from 1.000 to 1.007 g. |a| is therefore a
    // poor motion test. The meaningful signal is the residual left after gravity
    // is removed: ~0 at rest, ~1.2 m/s² for a gentle push.
    private let stillnessResidual = 0.20         // m/s² of kinematic acceleration
    private let stillnessGyroTolerance = 3.0     // deg/s
    private let stillnessDwell = 0.25            // s of continuous stillness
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
    private var sample = OdometrySample()

    /// Recent positions since the last re-anchor, for the visualizer trail.
    /// World metres, oldest first.
    private(set) var trail: [Vec3] = []
    private var trailTick = 0

    var current: OdometrySample { sample }

    /// Feed one IMU sample. `gravityWorld` is the unit vector pointing down in
    /// world coordinates, used to remove gravity from the measured specific force.
    func update(accel base: Vec3, gyroDegPerSec gyro: Vec3, orientation: Quaternion, now: Double) {
        // dt from arrival times; clamp so a stall cannot inject a huge step.
        var dt = 1.0 / 200.0
        if let last = lastAccelTime, now > last {
            dt = min(max(now - last, 0.001), 0.05)
        }
        lastAccelTime = now

        // ── World-frame acceleration ──────────────────────────────────────────
        // The accelerometer reports specific force: at rest it reads −g, so
        // adding +1 g along world-up yields zero. R maps base -> world.
        let m = orientation.rotationMatrix
        let aw = Vec3(
            x: m[0][0] * base.x + m[0][1] * base.y + m[0][2] * base.z,
            y: m[1][0] * base.x + m[1][1] * base.y + m[1][2] * base.z,
            z: m[2][0] * base.x + m[2][1] * base.y + m[2][2] * base.z
        )
        let g = 9.80665
        var kinematic = Vec3(x: aw.x * g, y: aw.y * g, z: aw.z * g + g)

        // Deadband: below this the sample is noise, not motion.
        let mag = kinematic.magnitude
        if mag < typeOne { kinematic = .zero }

        // ── Stillness test ────────────────────────────────────────────────────
        let gyroMag = gyro.magnitude
        let isStill = mag < stillnessResidual && gyroMag < stillnessGyroTolerance

        if isStill {
            stillSeconds += dt
            if stillSeconds >= stillnessDwell {
                // ZUPT: the true velocity is zero, so whatever we integrated is
                // error. Delete it, and re-anchor the origin.
                if moving {
                    bursts += 1
                    lastBurstDistance = burstPeak
                }
                velocity = .zero
                position = .zero
                burstPeak = 0
                moving = false
                trail.removeAll()
            }
        } else {
            stillSeconds = 0
            moving = true
        }

        // ── Integrate only while moving ───────────────────────────────────────
        if moving {
            velocity = velocity + kinematic.scaled(dt)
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
            lastBurstDistance: lastBurstDistance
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
        sample = OdometrySample()
    }
}
