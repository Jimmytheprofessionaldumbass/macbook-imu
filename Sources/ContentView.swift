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

// MARK: - 3D orientation view

struct DeviceBoxView: View {
    let orientation: Quaternion

    var body: some View {
        Canvas { ctx, canvasSize in
            let center = CGPoint(x: canvasSize.width / 2, y: canvasSize.height / 2)
            // Device units are ~1.0, so scale is pixels-per-unit: fill ~60% of the pane.
            let scale = min(canvasSize.width, canvasSize.height) * 0.30
            drawBox(ctx: ctx, center: center, scale: scale)
        }
        .frame(minWidth: 240, minHeight: 240)
    }

    private func drawBox(ctx: GraphicsContext, center: CGPoint, scale: CGFloat) {
        let matrix = orientation.rotationMatrix

        let halfW = 1.0
        let halfH = 0.62
        let halfD = 0.035

        // Eight corners in device space: x right, y toward the hinge, z out of the base.
        var corners: [(Double, Double, Double)] = []
        for sx in [-1.0, 1.0] {
            for sy in [-1.0, 1.0] {
                for sz in [-1.0, 1.0] {
                    corners.append((sx * halfW, sy * halfH, sz * halfD))
                }
            }
        }
        // Index layout from the loops above:
        //  0 (-,-,-)  1 (-,-,+)  2 (-,+,-)  3 (-,+,+)
        //  4 (+,-,-)  5 (+,-,+)  6 (+,+,-)  7 (+,+,+)
        let edgePairs: [(Int, Int)] = [
            (0, 4), (1, 5), (2, 6), (3, 7),      // along x
            (0, 2), (1, 3), (4, 6), (5, 7),      // along y
            (0, 1), (2, 3), (4, 5), (6, 7),      // along z
        ]

        func rotate(_ p: (Double, Double, Double)) -> (Double, Double, Double) {
            let x = matrix[0][0] * p.0 + matrix[0][1] * p.1 + matrix[0][2] * p.2
            let y = matrix[1][0] * p.0 + matrix[1][1] * p.1 + matrix[1][2] * p.2
            let z = matrix[2][0] * p.0 + matrix[2][1] * p.1 + matrix[2][2] * p.2
            return (x, y, z)
        }

        func project(_ p: (Double, Double, Double)) -> CGPoint {
            let r = rotate(p)
            return CGPoint(x: center.x + CGFloat(r.0 * scale), y: center.y - CGFloat(r.1 * scale))
        }

        func polygonPath(_ indices: [Int]) -> Path {
            let pts = indices.map { project(corners[$0]) }
            return Path { p in
                p.move(to: pts[0])
                for pt in pts.dropFirst() { p.addLine(to: pt) }
                p.closeSubpath()
            }
        }

        // Top face (z = +1) and bottom face (z = -1), back-to-front.
        let topZ = rotate((0.0, 0.0, halfD)).2
        let bottomZ = rotate((0.0, 0.0, -halfD)).2

        func fillFace(indices: [Int], color: Color) {
            let path = polygonPath(indices)
            ctx.fill(path, with: .color(color))
            ctx.stroke(path, with: .color(Color.accentColor.opacity(0.85)), lineWidth: 1.5)
        }

        if bottomZ < topZ {
            fillFace(indices: [0, 2, 6, 4], color: Color(nsColor: .controlBackgroundColor).opacity(0.5))
            fillFace(indices: [1, 3, 7, 5], color: Color.accentColor.opacity(0.28))
        } else {
            fillFace(indices: [1, 3, 7, 5], color: Color.accentColor.opacity(0.28))
            fillFace(indices: [0, 2, 6, 4], color: Color(nsColor: .controlBackgroundColor).opacity(0.5))
        }

        // Edges.
        for (a, b) in edgePairs {
            var path = Path()
            path.move(to: project(corners[a]))
            path.addLine(to: project(corners[b]))
            ctx.stroke(path, with: .color(Color.accentColor.opacity(0.8)), lineWidth: 1.4)
        }

        // Screen panel floating just above the top face.
        let panel: [(Double, Double, Double)] = [
            (-halfW * 0.86, -halfH * 0.66, halfD + 0.004),
            (halfW * 0.86, -halfH * 0.66, halfD + 0.004),
            (halfW * 0.86, halfH * 0.30, halfD + 0.004),
            (-halfW * 0.86, halfH * 0.30, halfD + 0.004),
        ]
        let panelPts = panel.map { project($0) }
        let panelPath = Path { p in
            p.move(to: panelPts[0])
            for pt in panelPts.dropFirst() { p.addLine(to: pt) }
            p.closeSubpath()
        }
        ctx.fill(panelPath, with: .color(Color.accentColor.opacity(0.5)))
        ctx.stroke(panelPath, with: .color(Color.accentColor.opacity(0.9)), lineWidth: 1)

        // Hinge edge (the +y edge, the back of the base).
        let hingeA = project((-halfW, halfH, 0))
        let hingeB = project((halfW, halfH, 0))
        var hinge = Path()
        hinge.move(to: hingeA)
        hinge.addLine(to: hingeB)
        ctx.stroke(hinge, with: .color(Color.orange), lineWidth: 3)

        // Gravity direction: device-down (0,0,-1) expressed in world axes.
        let down = (-matrix[2][0], -matrix[2][1], -matrix[2][2])
        var gravityPath = Path()
        gravityPath.move(to: center)
        gravityPath.addLine(to: CGPoint(x: center.x + CGFloat(down.0 * 0.9 * scale),
                                        y: center.y - CGFloat(down.1 * 0.9 * scale)))
        ctx.stroke(gravityPath, with: .color(Color.green), lineWidth: 2.5)

        // The device's own +z axis.
        let axisZ = (matrix[0][2], matrix[1][2], matrix[2][2])
        var axisPath = Path()
        axisPath.move(to: center)
        axisPath.addLine(to: CGPoint(x: center.x + CGFloat(axisZ.0 * 0.75 * scale),
                                     y: center.y - CGFloat(axisZ.1 * 0.75 * scale)))
        ctx.stroke(axisPath, with: .color(Color.cyan), lineWidth: 2)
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
            DeviceBoxView(orientation: model.orientation)
            Text("green = gravity · cyan = device +z · orange = hinge")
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
        accelCount = reading.accelCount
        gyroCount = reading.gyroCount
        accelTrace = stream.accelTrace
        gyroTrace = stream.gyroTrace
    }
}
