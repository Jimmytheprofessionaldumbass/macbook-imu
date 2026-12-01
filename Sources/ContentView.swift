// ContentView.swift — live IMU dashboard.
//
// Three panes:
//   * left   — a 3D "device" box drawn from the current attitude quaternion,
//              with the screen panel and hinge edge visible so rotation is legible;
//   * centre — numeric readouts (accel, gyro, orientation, rates, temperature);
//   * right  — a scrolling strip chart of |accel| and |gyro|.
//
// The sensor runs at 200 Hz (accel) / 100 Hz (gyro) in the background; the UI
// refreshes at 30 Hz.

import SwiftUI

// MARK: - 3D model view

/// Draws the actual MacBook as two hinged slabs: the base and the lid, with the
/// active display area marked on the lid. Everything is built in millimetres in
/// the base frame (see Geometry.swift), rotated by the live attitude, then
/// projected through a fixed front-above camera.
struct MacBookModelView: View {
    let orientation: Quaternion
    let lidAngle: Double

    private let cameraElevation = 0.62   // radians above the horizontal
    private let mmPerPixelDenominator: Double = 400

    var body: some View {
        Canvas { ctx, size in
            let origin = CGPoint(x: size.width / 2, y: size.height * 0.60)
            let scale = min(size.width, size.height) / 330.0
            draw(ctx: ctx, origin: origin, scale: scale)
        }
        .frame(minWidth: 240, minHeight: 260)
    }

    private func draw(ctx: GraphicsContext, origin: CGPoint, scale: CGFloat) {
        let m = orientation.rotationMatrix
        let ce = cos(cameraElevation), se = sin(cameraElevation)

        // base frame -> world (attitude) -> camera -> screen
        func project(_ p: Vec3) -> CGPoint {
            let wx = m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z
            let wy = m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z
            let wz = m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z
            let sx = wx
            let sy = wy * se + wz * ce
            return CGPoint(x: origin.x + CGFloat(sx) * scale,
                           y: origin.y - CGFloat(sy) * scale)
        }

        func depth(_ p: Vec3) -> Double {
            let wx = m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z
            let wy = m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z
            let wz = m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z
            return wy * ce - wz * se     // larger = further from camera
        }

        func path(_ pts: [CGPoint]) -> Path {
            Path { p in
                p.move(to: pts[0])
                for q in pts.dropFirst() { p.addLine(to: q) }
                p.closeSubpath()
            }
        }

        // Faces of a slab given 8 corners in the model's index order:
        // 0..3 bottom (z−), 4..7 top (z+), each ring ordered (−−, +−, ++, −+)
        func slabFaces(_ c: [Vec3]) -> [[Int]] {
            [
                [0, 1, 2, 3],   // bottom
                [4, 5, 6, 7],   // top
                [0, 1, 5, 4],   // front
                [1, 2, 6, 5],   // right
                [2, 3, 7, 6],   // back
                [3, 0, 4, 7],   // left
            ]
        }

        struct Face { let pts: [Vec3]; let depth: Double; let fill: Color; let stroke: Color }

        var faces: [Face] = []

        // ── Base ──
        let base = MacBookModel.baseCorners()
        let baseFill = Color(nsColor: .controlBackgroundColor)
        for f in slabFaces(base) {
            let pts = f.map { base[$0] }
            let d = pts.map(depth).reduce(0, +) / 4
            faces.append(Face(pts: pts, depth: d,
                              fill: baseFill,
                              stroke: Color.accentColor.opacity(0.55)))
        }

        // ── Lid ──
        let lid = MacBookModel.lidCorners(angleDegrees: lidAngle)
        let lidFill = Color(nsColor: .controlBackgroundColor)
        for f in slabFaces(lid) {
            let pts = f.map { lid[$0] }
            let d = pts.map(depth).reduce(0, +) / 4
            faces.append(Face(pts: pts, depth: d,
                              fill: lidFill,
                              stroke: Color.accentColor.opacity(0.55)))
        }

        // Painter's algorithm: far first.
        faces.sort { $0.depth > $1.depth }
        for face in faces {
            let p = path(face.pts.map(project))
            ctx.fill(p, with: .color(face.fill))
            ctx.stroke(p, with: .color(face.stroke), lineWidth: 1.2)
        }

        // ── Active display panel on the lid ──
        let panel = MacBookModel.displayCorners(angleDegrees: lidAngle)
        let panelPath = path(panel.map(project))
        ctx.fill(panelPath, with: .color(Color.accentColor.opacity(0.55)))
        ctx.stroke(panelPath, with: .color(Color.accentColor.opacity(0.95)), lineWidth: 1.5)

        // ── Hinge axis ──
        let hinge = MacBookModel.hingeOrigin
        let hw = MacBookModel.bodyWidth / 2
        var hingePath = Path()
        hingePath.move(to: project(Vec3(x: -hw, y: hinge.y, z: hinge.z)))
        hingePath.addLine(to: project(Vec3(x: hw, y: hinge.y, z: hinge.z)))
        ctx.stroke(hingePath, with: .color(Color.orange), lineWidth: 3)

        // ── Gravity ──
        // World-down expressed in the base frame is simply −z (because the
        // attitude matrix maps base→world, so m^T·(world-down) = (0,0,−1)).
        var g = Path()
        g.move(to: project(Vec3()))
        g.addLine(to: project(Vec3(x: 0, y: 0, z: -150)))
        ctx.stroke(g, with: .color(Color.green), lineWidth: 2.2)
        // Small arrowhead so the direction is unmistakable.
        let tip = project(Vec3(x: 0, y: 0, z: -150))
        let before = project(Vec3(x: 0, y: 0, z: -128))
        var head = Path()
        head.move(to: tip)
        head.addLine(to: CGPoint(x: before.x - 5, y: before.y))
        head.move(to: tip)
        head.addLine(to: CGPoint(x: before.x + 5, y: before.y))
        ctx.stroke(head, with: .color(Color.green), lineWidth: 2.2)

    }
}

// MARK: - Strip chart

struct StripChart: View {
    let accel: [Double]
    let gyro: [Double]

    var body: some View {
        Canvas { ctx, size in
            let w = size.width
            let h = size.height
            for i in 0...4 {
                let y = h * CGFloat(i) / 4
                var grid = Path()
                grid.move(to: CGPoint(x: 0, y: y))
                grid.addLine(to: CGPoint(x: w, y: y))
                ctx.stroke(grid, with: .color(Color.secondary.opacity(0.18)), lineWidth: 1)
            }
            drawSeries(ctx, values: accel, color: Color.green, maxValue: 2.0, width: w, height: h)
            drawSeries(ctx, values: gyro, color: Color.cyan, maxValue: 180, width: w, height: h)
        }
        .background(Color(nsColor: .textBackgroundColor))
        .clipShape(RoundedRectangle(cornerRadius: 8))
        .overlay(RoundedRectangle(cornerRadius: 8).stroke(Color(nsColor: .separatorColor)))
    }

    private func drawSeries(_ ctx: GraphicsContext, values: [Double], color: Color, maxValue: Double, width: CGFloat, height: CGFloat) {
        guard values.count > 1 else { return }
        var path = Path()
        let step = width / CGFloat(values.count - 1)
        for (i, raw) in values.enumerated() {
            let clamped = max(-maxValue, min(maxValue, raw))
            let x = CGFloat(i) * step
            let y = height - CGFloat(clamped / maxValue) * height
            if i == 0 {
                path.move(to: CGPoint(x: x, y: y))
            } else {
                path.addLine(to: CGPoint(x: x, y: y))
            }
        }
        ctx.stroke(path, with: .color(color.opacity(0.9)), lineWidth: 1.6)
    }
}

// MARK: - Readout row

struct ReadoutRow: View {
    let label: String
    let value: String
    var tint: Color = Color.primary

    var body: some View {
        HStack {
            Text(label)
                .font(.system(size: 12, weight: .medium, design: .monospaced))
                .foregroundStyle(Color.secondary)
            Spacer(minLength: 8)
            Text(value)
                .font(.system(size: 13, weight: .semibold, design: .monospaced))
                .foregroundStyle(tint)
        }
    }
}

// MARK: - Root view

struct ContentView: View {
    @StateObject private var model = IMUViewModel()

    var body: some View {
        VStack(spacing: 0) {
            header
            Divider()
            HSplitView {
                devicePane
                numbersPane
                chartPane
            }
            .padding(.bottom, 8)
        }
        .frame(minWidth: 940, idealWidth: 1000, minHeight: 660, idealHeight: 700)
        .onAppear { model.start() }
        .onDisappear { model.stop() }
        .onReceive(NotificationCenter.default.publisher(for: .macIMUWillTerminate)) { _ in
            model.stop()
        }
    }

    private var devicePane: some View {
        VStack(spacing: 8) {
            MacBookModelView(orientation: model.orientation,
                             lidAngle: model.lidAngle ?? 105)
            Text("orange = hinge · blue = display panel · green = gravity")
                .font(.system(size: 10))
                .foregroundStyle(Color.secondary)
        }
        .padding(14)
        .frame(minWidth: 280)
    }

    private var numbersPane: some View {
        VStack(alignment: .leading, spacing: 8) {
            ScrollView(.vertical, showsIndicators: true) {
                VStack(alignment: .leading, spacing: 8) {
                    group("ACCELEROMETER") {
                        ReadoutRow(label: "x", value: fmt(model.accel.x, 4) + " g", tint: Color.green)
                        ReadoutRow(label: "y", value: fmt(model.accel.y, 4) + " g", tint: Color.green)
                        ReadoutRow(label: "z", value: fmt(model.accel.z, 4) + " g", tint: Color.green)
                        ReadoutRow(label: "|a|", value: fmt(model.accelMagnitude, 4) + " g")
                        ReadoutRow(label: "rate", value: fmt(model.accelRate, 0) + " Hz")
                    }
                    group("GYROSCOPE") {
                        ReadoutRow(label: "x", value: fmt(model.gyro.x, 2) + " °/s", tint: Color.cyan)
                        ReadoutRow(label: "y", value: fmt(model.gyro.y, 2) + " °/s", tint: Color.cyan)
                        ReadoutRow(label: "z", value: fmt(model.gyro.z, 2) + " °/s", tint: Color.cyan)
                        ReadoutRow(label: "bias xyz", value: fmt(model.bias.x, 2) + ", " + fmt(model.bias.y, 2) + ", " + fmt(model.bias.z, 2))
                        ReadoutRow(label: "rate", value: fmt(model.gyroRate, 0) + " Hz")
                    }
                    group("ORIENTATION") {
                        ReadoutRow(label: "roll  (x)", value: fmt(model.roll, 1) + "°")
                        ReadoutRow(label: "pitch (y)", value: fmt(model.pitch, 1) + "°")
                        ReadoutRow(label: "yaw   (z)", value: fmt(model.yaw, 1) + "°")
                        ReadoutRow(label: "quat", value: model.quatText)
                        ReadoutRow(label: "gravity", value: model.gravityText)
                    }
                    group("LID / HINGE") {
                        ReadoutRow(
                            label: "lid angle",
                            value: model.lidAngle.map { fmt($0, 0) + "°" } ?? "—",
                            tint: Color.orange
                        )
                        ReadoutRow(label: "hinge offset", value: "215 mm")
                        ReadoutRow(label: "display", value: "290 × 188.5 mm")
                    }
                    group("SENSOR") {
                        ReadoutRow(label: "temperature", value: fmt(model.temperature, 1) + " °C")
                        ReadoutRow(label: "samples a/g", value: "\(model.accelCount) / \(model.gyroCount)")
                        ReadoutRow(label: "state", value: model.stateText, tint: model.stateTint)
                    }
                }
            }
        }
        .padding(14)
        .frame(minWidth: 265, idealWidth: 290)
    }

    private var chartPane: some View {
        VStack(spacing: 8) {
            StripChart(accel: model.accelTrace, gyro: model.gyroTrace)
            HStack(spacing: 14) {
                Label("|accel| (0–2 g)", systemImage: "circle.fill").foregroundStyle(Color.green)
                Label("|gyro| (0–180 °/s)", systemImage: "circle.fill").foregroundStyle(Color.cyan)
            }
            .font(.system(size: 10))
            .foregroundStyle(Color.secondary)
        }
        .padding(14)
        .frame(minWidth: 220)
    }

    private var header: some View {
        HStack {
            VStack(alignment: .leading, spacing: 2) {
                Text("MacBook IMU — live motion readout")
                    .font(.system(size: 14, weight: .bold))
                Text("Bosch BMI286 on the AOP sensor hub · SPU HID path · no root needed")
                    .font(.system(size: 10))
                    .foregroundStyle(Color.secondary)
            }
            Spacer()
            Button("Recalibrate") { model.recalibrate() }
                .controlSize(.small)
            Button("Quit") { NSApplication.shared.terminate(nil) }
                .controlSize(.small)
            Circle()
                .fill(model.stateTint)
                .frame(width: 9, height: 9)
        }
        .padding(.horizontal, 14)
        .padding(.vertical, 8)
    }

    @ViewBuilder
    private func group<Content: View>(_ title: String, @ViewBuilder content: () -> Content) -> some View {
        VStack(alignment: .leading, spacing: 4) {
            Text(title)
                .font(.system(size: 9, weight: .bold))
                .foregroundStyle(Color.secondary.opacity(0.7))
            content()
        }
        .padding(9)
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(nsColor: .controlBackgroundColor).opacity(0.6))
        .clipShape(RoundedRectangle(cornerRadius: 8))
    }

    private func fmt(_ v: Double, _ places: Int) -> String {
        String(format: "%.\(places)f", v)
    }
}

// MARK: - View model

final class IMUViewModel: ObservableObject {
    @Published var orientation = Quaternion()
    @Published var accel = Vec3()
    @Published var gyro = Vec3()
    @Published var bias = Vec3()
    @Published var accelMagnitude: Double = 0
    @Published var accelRate: Double = 0
    @Published var gyroRate: Double = 0
    @Published var roll: Double = 0
    @Published var pitch: Double = 0
    @Published var yaw: Double = 0
    @Published var temperature: Double = 0
    @Published var lidAngle: Double? = nil
    @Published var accelCount = 0
    @Published var gyroCount = 0
    @Published var stateText = "idle"
    @Published var stateTint = Color.gray
    @Published var accelTrace: [Double] = []
    @Published var gyroTrace: [Double] = []

    private let stream = IMUStream()
    private var timer: Timer?

    var quatText: String {
        let q = orientation
        return String(format: "%.3f %.3f %.3f %.3f", q.w, q.x, q.y, q.z)
    }

    var gravityText: String {
        let m = accel.magnitude
        guard m > 0.001 else { return "—" }
        let g = accel.scaled(1 / m)
        return String(format: "%.3f %.3f %.3f", g.x, g.y, g.z)
    }

    func start() {
        stream.onStateChange = { [weak self] state in
            DispatchQueue.main.async {
                switch state {
                case .idle:
                    self?.stateText = "idle"
                    self?.stateTint = Color.gray
                case .starting:
                    self?.stateText = "starting…"
                    self?.stateTint = Color.yellow
                case .running:
                    self?.stateText = "running"
                    self?.stateTint = Color.green
                case .failed(let message):
                    self?.stateText = message
                    self?.stateTint = Color.red
                }
            }
        }
        stream.start()
        timer = Timer.scheduledTimer(withTimeInterval: 1.0 / 30.0, repeats: true) { [weak self] _ in
            self?.tick()
        }
    }

    func stop() {
        timer?.invalidate()
        timer = nil
        stream.stop()
    }

    func recalibrate() {
        stream.recalibrate()
    }

    private func tick() {
        let reading = stream.currentReading
        let euler = reading.orientation.euler
        orientation = reading.orientation
        accel = reading.accel
        gyro = reading.gyro
        bias = reading.bias
        accelMagnitude = reading.accel.magnitude
        accelRate = reading.accelRate
        gyroRate = reading.gyroRate
        roll = euler.roll
        pitch = euler.pitch
        yaw = euler.yaw
        temperature = reading.temperature
        lidAngle = reading.lidAngle
        accelCount = reading.accelCount
        gyroCount = reading.gyroCount
        accelTrace = stream.accelTrace
        gyroTrace = stream.gyroTrace
    }
}
