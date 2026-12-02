// IMU.swift — live Apple Silicon SPU IMU (Bosch BMI286) reader.
//
// The IMU is not exposed by any public macOS API (CoreMotion's CMMotionManager is
// API_UNAVAILABLE(macos)). It lives on the always-on processor's sensor hub and is
// published as vendor HID devices:
//
//   usage page 0xFF00, usage 3  -> accelerometer
//   usage page 0xFF00, usage 9  -> gyroscope
//   transport "SPU"            -> required; the internal keyboard/trackpad
//                                 (SPI transport) also exposes page 0xFF00 usage 3
//
// Each input report is 22 bytes:
//   0..3   u32 sample counter
//   4..5   zero
//   6..17  i32 x, y, z   (fixed point x 65536)
//   18..21 i32 temperature (degC x 65536)
//
// The sensors idle until their AppleSPUHIDDriver is told to stream:
//   SensorPropertyReportingState = 1
//   SensorPropertyPowerState      = 1
//   ReportInterval                = microseconds
// Setting ReportInterval back to 0 is what actually stops them.
//
// The hardware/IOKit facts here were established by prior reverse engineering and
// re-verified on this machine (2026-11-29): readings are taken as a normal user
// (no root), accel runs at 200 Hz, gyro at 100 Hz, and a flat laptop reads
// |a| ~= 0.99 g with z ~= -0.99.

import Foundation
import IOKit
import IOKit.hid

// MARK: - Vector

struct Vec3: Equatable {
    var x: Double = 0
    var y: Double = 0
    var z: Double = 0

    static let zero = Vec3()

    var magnitude: Double { (x * x + y * y + z * z).squareRoot() }

    func scaled(_ s: Double) -> Vec3 { Vec3(x: x * s, y: y * s, z: z * s) }

    static func + (a: Vec3, b: Vec3) -> Vec3 { Vec3(x: a.x + b.x, y: a.y + b.y, z: a.z + b.z) }
    static func - (a: Vec3, b: Vec3) -> Vec3 { Vec3(x: a.x - b.x, y: a.y - b.y, z: a.z - b.z) }
    static func * (a: Vec3, s: Double) -> Vec3 { a.scaled(s) }
}

struct Quaternion {
    var w: Double = 1
    var x: Double = 0
    var y: Double = 0
    var z: Double = 0

    var normalized: Quaternion {
        let n = (w * w + x * x + y * y + z * z).squareRoot()
        guard n > 1e-12 else { return Quaternion() }
        return Quaternion(w: w / n, x: x / n, y: y / n, z: z / n)
    }

    /// Rotation matrix rows, mapping device axes into world axes.
    var rotationMatrix: [[Double]] {
        let q = normalized
        return [
            [1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.w * q.z), 2 * (q.x * q.z + q.w * q.y)],
            [2 * (q.x * q.y + q.w * q.z), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z - q.w * q.x)],
            [2 * (q.x * q.z - q.w * q.y), 2 * (q.y * q.z + q.w * q.x), 1 - 2 * (q.x * q.x + q.y * q.y)],
        ]
    }

    /// Euler angles in degrees: roll (x), pitch (y), yaw (z).
    var euler: (roll: Double, pitch: Double, yaw: Double) {
        let q = normalized
        let sinRoll = 2 * (q.w * q.x + q.y * q.z)
        let cosRoll = 1 - 2 * (q.x * q.x + q.y * q.y)
        let roll = atan2(sinRoll, cosRoll) * 180 / .pi
        let sinPitch = max(-1, min(1, 2 * (q.w * q.y - q.z * q.x)))
        let pitch = asin(sinPitch) * 180 / .pi
        let sinYaw = 2 * (q.w * q.z + q.x * q.y)
        let cosYaw = 1 - 2 * (q.y * q.y + q.z * q.z)
        let yaw = atan2(sinYaw, cosYaw) * 180 / .pi
        return (roll, pitch, yaw)
    }

    static func + (a: Quaternion, b: Quaternion) -> Quaternion {
        Quaternion(w: a.w + b.w, x: a.x + b.x, y: a.y + b.y, z: a.z + b.z)
    }

    static func * (a: Quaternion, b: Quaternion) -> Quaternion {
        Quaternion(
            w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
        )
    }

    static func fromAxisAngle(axis: Vec3, radians: Double) -> Quaternion {
        let n = axis.magnitude
        guard n > 1e-12 else { return Quaternion() }
        let s = sin(radians / 2)
        return Quaternion(w: cos(radians / 2), x: axis.x / n * s, y: axis.y / n * s, z: axis.z / n * s)
    }
}

// MARK: - Mahony AHRS

/// Complementary orientation filter: integrates the gyroscope, and pulls the
/// result toward the gravity vector measured by the accelerometer. Follows
/// Mahony's 2011 "AHRS" formulation (quaternion form, error feedback).
///
/// Yaw is not observable from gravity alone, so yaw is gyro-integrated and
/// drifts slowly; the other two angles are absolute.
final class AHRS {
    private var q = Quaternion()
    private var integralError = Vec3()
    private var seeded = false

    var kP = 1.0
    var kI = 0.05

    var quaternion: Quaternion { q }
    var isSeeded: Bool { seeded }

    func reset() {
        q = Quaternion()
        integralError = .zero
        seeded = false
    }

    /// Seed the attitude from gravity so roll/pitch are absolute from the first frame.
    func seed(accel a: Vec3) {
        let n = a.magnitude
        guard n > 0.3 else { return }
        let ax = a.x / n, ay = a.y / n, az = a.z / n
        // Device frame: +x right, +y along the base toward the hinge, +z up out of the base.
        // A flat laptop has a = (0, 0, -1).
        let pitch0 = atan2(-ax, -az)
        let roll0 = atan2(ay, -az)
        let cp = cos(pitch0 / 2), sp = sin(pitch0 / 2)
        let cr = cos(roll0 / 2), sr = sin(roll0 / 2)
        q = Quaternion(w: cr * cp, x: sr * cp, y: cr * sp, z: -sr * sp).normalized
        seeded = true
    }

    func update(accel a: Vec3, gyro g: Vec3, dt: Double) {
        guard dt > 1e-6 else { return }
        let norm = a.magnitude
        guard norm >= 0.3 else { return }   // ignore samples taken during violent motion

        if !seeded {
            seed(accel: a)
            return
        }

        var gx = g.x * .pi / 180
        var gy = g.y * .pi / 180
        var gz = g.z * .pi / 180

        let inv = 1 / norm
        let ax = a.x * inv, ay = a.y * inv, az = a.z * inv

        // Gravity direction predicted by the current attitude.
        let vx = 2 * (q.x * q.z - q.w * q.y)
        let vy = 2 * (q.w * q.x + q.y * q.z)
        let vz = q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z

        // Error between measured and predicted gravity.
        let ex = ay * (-vz) - az * (-vy)
        let ey = az * (-vx) - ax * (-vz)
        let ez = ax * (-vy) - ay * (-vx)

        integralError = integralError + Vec3(x: ex, y: ey, z: ez).scaled(kI * dt)
        gx += kP * ex + integralError.x
        gy += kP * ey + integralError.y
        gz += kP * ez + integralError.z

        let half = 0.5 * dt
        let dq = Quaternion(
            w: (-q.x * gx - q.y * gy - q.z * gz) * half,
            x: (q.w * gx + q.y * gz - q.z * gy) * half,
            y: (q.w * gy - q.x * gz + q.z * gx) * half,
            z: (q.w * gz + q.x * gy - q.y * gx) * half
        )
        q = (q + dq).normalized
    }
}

// MARK: - Lid angle sensor

/// Reads the MacBook lid-angle sensor: HID sensor page 0x20, usage 0x8A (138),
/// feature report 1 → three bytes `[reportID, angleLo, angleHi]` little-endian
/// degrees. Polled, because it does not stream.
///
/// TRAP: the IOHIDManager must be retained for as long as the device is used.
/// If it is released (e.g. it was a local in a function that returned), ARC
/// closes the underlying device and every later GetReport fails.
final class LidAngleSensor {
    private static let page = 0x20
    private static let usage = 0x8A
    private static let vid = 0x05AC
    private static let pid = 0x8104

    private var manager: IOHIDManager?
    private var device: IOHIDDevice?
    private var lastGood: Double?
    private(set) var lastError: String?

    func start() {
        let options = IOOptionBits(kIOHIDOptionsTypeNone)
        let manager = IOHIDManagerCreate(kCFAllocatorDefault, options)
        let match: [String: Any] = [
            kIOHIDDeviceUsagePageKey as String: Self.page,
            kIOHIDDeviceUsageKey as String: Self.usage,
            kIOHIDTransportKey as String: "SPU",
        ]
        IOHIDManagerSetDeviceMatching(manager, match as CFDictionary)
        guard IOHIDManagerOpen(manager, options) == kIOReturnSuccess else {
            lastError = "lid: IOHIDManagerOpen failed"
            return
        }
        guard let devices = IOHIDManagerCopyDevices(manager) as? Set<IOHIDDevice>, !devices.isEmpty else {
            lastError = "lid: no sensor matched (page 0x20 usage 0x8A, SPU)"
            return
        }
        for candidate in devices {
            guard IOHIDDeviceOpen(candidate, options) == kIOReturnSuccess else { continue }
            if readAngle(from: candidate) != nil {
                self.device = candidate
                self.manager = manager      // keep manager alive with the device
                lastError = nil
                return
            }
            IOHIDDeviceClose(candidate, options)
        }
        lastError = "lid: matched devices but none answered feature report 1"
    }

    /// Current lid angle in degrees: 0 = closed, ~90 = upright, up to ~180.
    ///
    /// The sensor returns the occasional glitched report (e.g. `01 66 01` =
    /// 358°, where the high byte flipped). A single read is therefore not
    /// trustworthy: take the first plausible value from a few attempts, and
    /// otherwise repeat the last good one so the UI never flickers to "—".
    func readAngle() -> Double? {
        guard let device else { return lastGood }
        for _ in 0..<3 {
            if let value = readAngle(from: device) {
                lastGood = value
                return value
            }
        }
        return lastGood
    }

    private func readAngle(from device: IOHIDDevice) -> Double? {
        var bytes = [UInt8](repeating: 0, count: 8)
        var length = CFIndex(bytes.count)
        let result = IOHIDDeviceGetReport(device, kIOHIDReportTypeFeature, 1, &bytes, &length)
        guard result == kIOReturnSuccess, length >= 3 else { return nil }
        let raw = Int(bytes[1]) | (Int(bytes[2]) << 8)
        // 1 is the docked/closed sentinel; anything above 200 is a bad transient.
        if raw == 1 { return 0 }
        guard (0...200).contains(raw) else { return nil }
        return Double(raw)
    }

    func stop() {
        if let device { IOHIDDeviceClose(device, IOOptionBits(kIOHIDOptionsTypeNone)) }
        if let manager { IOHIDManagerClose(manager, IOOptionBits(kIOHIDOptionsTypeNone)) }
        device = nil
        manager = nil
    }

    deinit { stop() }
}

// MARK: - Sensor plumbing

private enum SensorKind: Int {
    case accel = 3
    case gyro = 9
}

private struct IMUConstants {
    static let pageVendor: Int = 0xFF00
    static let reportLength = 22
    static let dataOffset = 6
    static let scale = 65536.0
    static let accelIntervalUS: Int32 = 5_000     // 200 Hz
    static let gyroIntervalUS: Int32 = 10_000     // 100 Hz
    static let reportBufferSize = 64
}

/// One decoded report.
struct IMUReading {
    var accel = Vec3()
    var gyro = Vec3()
    var temperature = 0.0
    var accelCount = 0
    var gyroCount = 0
    var accelRate = 0.0
    var gyroRate = 0.0
    var orientation = Quaternion()
    var gravity = Vec3()
    var bias = Vec3()
    var lidAngle: Double? = nil
    var odometry = OdometrySample()
    var trail: [Vec3] = []
    var lastUpdate = Date()
}

/// Live IMU stream. Opens the SPU HID devices, wakes the sensor hub, and keeps
/// the latest decoded values plus an orientation estimate.
final class IMUStream {
    enum State: Equatable {
        case idle
        case starting
        case running(accel: Bool, gyro: Bool)
        case failed(String)
    }

    // MARK: C callback context

    private final class Context {
        weak var stream: IMUStream?
        let kind: SensorKind
        init(stream: IMUStream, kind: SensorKind) {
            self.stream = stream
            self.kind = kind
        }
    }

    private final class DeviceHandle {
        let device: IOHIDDevice
        let buffer: UnsafeMutablePointer<UInt8>
        let context: Context
        init(device: IOHIDDevice, buffer: UnsafeMutablePointer<UInt8>, context: Context) {
            self.device = device
            self.buffer = buffer
            self.context = context
        }
        deinit { buffer.deallocate() }
    }

    // MARK: State

    private let lock = NSLock()
    private var state: State = .idle
    private var reading = IMUReading()
    private var handles: [DeviceHandle] = []
    private var managers: [IOHIDManager] = []
    private var runLoopThread: Thread?
    private var runLoopRef: CFRunLoop?
    private let ahrs = AHRS()
    private let lid = LidAngleSensor()
    private let odometry = Odometry()

    private var gyroBias = Vec3()
    private var biasSamples: [Vec3] = []
    private var calibrating = true
    private var lastGyroTime: Double?
    private var lastAccelTime: Double?
    private var accelWindow: [Double] = []
    private var gyroWindow: [Double] = []
    private var accelRateCount = 0
    private var gyroRateCount = 0
    private var accelRateTime: Double?
    private var gyroRateTime: Double?
    private var recentAccel: [Vec3] = []

    /// Rolling trace of |accel| (g) and |gyro| (deg/s) for the strip chart.
    var accelTrace: [Double] = []
    var gyroTrace: [Double] = []

    var onStateChange: ((State) -> Void)?

    // MARK: Lifecycle

    func start() {
        lock.lock()
        var alreadyRunning = false
        if case .running = state { alreadyRunning = true }
        lock.unlock()
        if alreadyRunning { return }

        setState(.starting)

        // The lid-angle sensor is polled, so it just needs opening.
        lid.start()

        // Wake the sensor hub first, otherwise the HID devices stay silent.
        wakeDriver(usage: SensorKind.accel.rawValue, intervalUS: IMUConstants.accelIntervalUS)
        wakeDriver(usage: SensorKind.gyro.rawValue, intervalUS: IMUConstants.gyroIntervalUS)

        let thread = Thread { [weak self] in self?.runLoopMain() }
        thread.name = "com.claw.macimu.spu"
        thread.qualityOfService = .userInitiated
        runLoopThread = thread
        thread.start()
    }

    func stop() {
        stopDrivers()
        lid.stop()
        if let rl = runLoopRef {
            CFRunLoopStop(rl)
        }
        lock.lock()
        handles.removeAll()
        managers.removeAll()
        lock.unlock()
        setState(.idle)
    }

    // MARK: Public read

    var currentState: State {
        lock.lock(); defer { lock.unlock() }
        return state
    }

    var currentReading: IMUReading {
        lock.lock(); defer { lock.unlock() }
        var snapshot = reading
        // The lid is independent of the IMU stream and is polled, so read it here.
        snapshot.lidAngle = lid.readAngle()
        snapshot.odometry = odometry.current
        snapshot.trail = odometry.trail
        return snapshot
    }

    /// Forget accumulated displacement: re-anchor the odometry at the origin.
    func zeroDisplacement() {
        lock.lock()
        odometry.zeroPosition()
        reading.odometry = odometry.current
        reading.trail = odometry.trail
        lock.unlock()
    }

    /// Re-zero the attitude and re-measure the gyro bias.
    func recalibrate() {
        lock.lock()
        odometry.reset()
        ahrs.reset()
        calibrating = true
        biasSamples.removeAll()
        lock.unlock()
    }

    // MARK: Sensor hub wake/stop

    private func wakeDriver(usage: Int, intervalUS: Int32) {
        var iterator: io_iterator_t = 0
        guard IOServiceGetMatchingServices(kIOMainPortDefault, IOServiceMatching("AppleSPUHIDDriver"), &iterator) == KERN_SUCCESS else { return }
        defer { IOObjectRelease(iterator) }
        while true {
            let service = IOIteratorNext(iterator)
            if service == IO_OBJECT_NULL { break }
            defer { IOObjectRelease(service) }
            guard let page = intProperty(service, "PrimaryUsagePage"), let u = intProperty(service, "PrimaryUsage"),
                  page == IMUConstants.pageVendor, u == usage else { continue }
            setIntProperty(service, "SensorPropertyReportingState", 1)
            setIntProperty(service, "SensorPropertyPowerState", 1)
            setIntProperty(service, "ReportInterval", Int(intervalUS))
        }
    }

    private func stopDrivers() {
        for usage in [SensorKind.accel.rawValue, SensorKind.gyro.rawValue] {
            var iterator: io_iterator_t = 0
            guard IOServiceGetMatchingServices(kIOMainPortDefault, IOServiceMatching("AppleSPUHIDDriver"), &iterator) == KERN_SUCCESS else { continue }
            defer { IOObjectRelease(iterator) }
            while true {
                let service = IOIteratorNext(iterator)
                if service == IO_OBJECT_NULL { break }
                defer { IOObjectRelease(service) }
                guard let page = intProperty(service, "PrimaryUsagePage"), let u = intProperty(service, "PrimaryUsage"),
                      page == IMUConstants.pageVendor, u == usage else { continue }
                // ReportInterval = 0 is what actually stops the stream.
                setIntProperty(service, "ReportInterval", 0)
            }
        }
    }

    // MARK: HID attach

    private func runLoopMain() {
        let rl = CFRunLoopGetCurrent()
        lock.lock(); runLoopRef = rl; lock.unlock()

        var accelAttached = false
        var gyroAttached = false
        lock.lock()
        accelAttached = attach(SensorKind.accel)
        gyroAttached = attach(SensorKind.gyro)
        lock.unlock()

        if !accelAttached && !gyroAttached {
            setState(.failed("No SPU motion devices found (page 0xFF00 usage 3/9, transport SPU)."))
            return
        }
        setState(.running(accel: accelAttached, gyro: gyroAttached))
        CFRunLoopRun()
    }

    /// Match the SPU transport as well as the usage: the internal keyboard and
    /// trackpad also publish page 0xFF00 usage 3 over SPI.
    private func attach(_ kind: SensorKind) -> Bool {
        let page = IMUConstants.pageVendor
        let usage = kind.rawValue
        let match = [
            kIOHIDPrimaryUsagePageKey as String: page,
            kIOHIDPrimaryUsageKey as String: usage,
            kIOHIDTransportKey as String: "SPU",
        ] as CFDictionary
        let manager = IOHIDManagerCreate(kCFAllocatorDefault, 0)
        IOHIDManagerSetDeviceMatching(manager, match)
        guard IOHIDManagerOpen(manager, 0) == kIOReturnSuccess else { return false }
        guard let devices = IOHIDManagerCopyDevices(manager) as? Set<IOHIDDevice>, !devices.isEmpty else { return false }

        for device in devices {
            let buffer = UnsafeMutablePointer<UInt8>.allocate(capacity: IMUConstants.reportBufferSize)
            buffer.initialize(repeating: 0, count: IMUConstants.reportBufferSize)
            let context = Context(stream: self, kind: kind)
            IOHIDDeviceRegisterInputReportCallback(
                device,
                buffer,
                IMUConstants.reportBufferSize,
                { contextPointer, result, sender, type, reportID, report, reportLength in
                    guard let contextPointer else { return }
                    let ctx = Unmanaged<Context>.fromOpaque(contextPointer).takeUnretainedValue()
                    ctx.stream?.handle(report: report, length: reportLength, kind: ctx.kind)
                },
                Unmanaged.passUnretained(context).toOpaque()
            )
            IOHIDDeviceScheduleWithRunLoop(device, CFRunLoopGetCurrent(), CFRunLoopMode.defaultMode.rawValue)
            handles.append(DeviceHandle(device: device, buffer: buffer, context: context))
        }
        managers.append(manager)
        return !handles.isEmpty
    }

    // MARK: Report handling

    fileprivate func handle(report: UnsafePointer<UInt8>, length: CFIndex, kind: SensorKind) {
        guard length >= IMUConstants.reportLength else { return }

        func int32(at offset: Int) -> Int32 {
            let p = report.advanced(by: offset)
            let raw = UInt32(p[0]) | (UInt32(p[1]) << 8) | (UInt32(p[2]) << 16) | (UInt32(p[3]) << 24)
            return Int32(bitPattern: raw)
        }

        let x = Double(int32(at: IMUConstants.dataOffset)) / IMUConstants.scale
        let y = Double(int32(at: IMUConstants.dataOffset + 4)) / IMUConstants.scale
        let z = Double(int32(at: IMUConstants.dataOffset + 8)) / IMUConstants.scale
        let temp = Double(int32(at: IMUConstants.dataOffset + 12)) / IMUConstants.scale
        let now = Date().timeIntervalSince1970

        lock.lock()
        defer { lock.unlock() }

        reading.temperature = temp

        switch kind {
        case .accel:
            reading.accel = Vec3(x: x, y: y, z: z)
            reading.accelCount += 1
            // Rate = samples / elapsed over a 0.5 s window. Counting samples is
            // robust; averaging instantaneous 1/dt is not, because reports arrive
            // in bursts and 1/dt spikes on every gap.
            accelRateCount += 1
            if accelRateTime == nil { accelRateTime = now }
            if let t0 = accelRateTime, now - t0 >= 0.5 {
                reading.accelRate = Double(accelRateCount) / (now - t0)
                accelRateCount = 0
                accelRateTime = now
            }
            recentAccel.append(Vec3(x: x, y: y, z: z))
            if recentAccel.count > 120 { recentAccel.removeFirst() }

        case .gyro:
            var g = Vec3(x: x, y: y, z: z)
            if calibrating {
                // Estimate the resting bias over the first second.
                biasSamples.append(g)
                if biasSamples.count >= 100 {
                    let sorted = biasSamples.sorted { abs($0.x) + abs($0.y) + abs($0.z) < abs($1.x) + abs($1.y) + abs($1.z) }
                    let take = sorted.prefix(60)
                    gyroBias = Vec3(
                        x: take.reduce(0) { $0 + $1.x } / Double(take.count),
                        y: take.reduce(0) { $0 + $1.y } / Double(take.count),
                        z: take.reduce(0) { $0 + $1.z } / Double(take.count)
                    )
                    calibrating = false
                }
            }
            g = g - gyroBias
            reading.gyro = g
            reading.gyroCount += 1
            gyroRateCount += 1
            if gyroRateTime == nil { gyroRateTime = now }
            if let t0 = gyroRateTime, now - t0 >= 0.5 {
                reading.gyroRate = Double(gyroRateCount) / (now - t0)
                gyroRateCount = 0
                gyroRateTime = now
            }
        }

        // Fuse the latest accel + gyro into the attitude estimate.
        if kind == .gyro {
            let dt = lastGyroTime != nil ? 0.01 : 0.01
            ahrs.update(accel: reading.accel, gyro: reading.gyro, dt: dt)
            reading.orientation = ahrs.quaternion
            reading.gravity = reading.accel.magnitude > 0.05 ? reading.accel.scaled(1 / reading.accel.magnitude) : .zero
        }

        reading.bias = gyroBias
        // Displacement: only advances while genuinely moving; rest re-anchors.
        odometry.update(accel: reading.accel,
                        gyroDegPerSec: reading.gyro,
                        orientation: reading.orientation,
                        now: now)
        reading.odometry = odometry.current
        reading.trail = odometry.trail
        reading.lastUpdate = Date()
        accelTrace.append(reading.accel.magnitude)
        gyroTrace.append(reading.gyro.magnitude)
        if accelTrace.count > 240 { accelTrace.removeFirst() }
        if gyroTrace.count > 240 { gyroTrace.removeFirst() }
    }

    // MARK: Registry helpers

    private func intProperty(_ service: io_service_t, _ key: String) -> Int? {
        guard let ref = IORegistryEntryCreateCFProperty(service, key as CFString, kCFAllocatorDefault, 0)?.takeRetainedValue(),
              CFGetTypeID(ref) == CFNumberGetTypeID() else { return nil }
        let number = unsafeBitCast(ref, to: CFNumber.self)
        var value = 0
        guard CFNumberGetValue(number, .intType, &value) else { return nil }
        return value
    }

    @discardableResult
    private func setIntProperty(_ service: io_service_t, _ key: String, _ value: Int) -> Bool {
        var v = Int32(value)
        guard let number = CFNumberCreate(kCFAllocatorDefault, .sInt32Type, &v) else { return false }
        return IORegistryEntrySetCFProperty(service, key as CFString, number) == KERN_SUCCESS
    }

    private func setState(_ newState: State) {
        lock.lock()
        let changed = state != newState
        state = newState
        lock.unlock()
        if changed { onStateChange?(newState) }
    }
}
