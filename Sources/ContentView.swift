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

/// Draws the MacBook as two hinged slabs on a world grid.
///
/// Two camera modes, because they answer different questions:
///   * WORLD  — camera is fixed to the desk. The laptop moves and tilts, so you
///              see its true attitude relative to gravity and the world.
///   * DEVICE — camera is locked to the laptop. The laptop always looks like a
///              laptop and the *world* (grid + gravity) swings around it, which
///              makes the shape and the lid legible at any attitude.
/// What the camera is bolted to.
enum AnchorMode: String, CaseIterable {
    case world   = "World"     // fixed to the desk
    case device  = "Device"    // fixed to the laptop body
    case display = "Display"   // fixed to the screen panel (the panel is the origin)
}

struct MacBookModelView: View {
    let orientation: Quaternion
    let lidAngle: Double
    let mode: AnchorMode
    let trail: [Vec3]
    /// Displacement from the last rest anchor, in millimetres (world axes).
    let worldOffset: Vec3

    private let cameraElevation = 0.55      // radians above horizontal
    private let gridHalf: Double = 300      // mm
    private let gridStep: Double = 60       // mm

    // Aluminium-ish materials: fixed colours so the solid reads in both light
    // and dark appearance (system background colours vanish in dark mode).
    private let topMaterial   = Color(red: 0.78, green: 0.80, blue: 0.83)
    private let sideMaterial  = Color(red: 0.62, green: 0.64, blue: 0.68)
    private let backMaterial  = Color(red: 0.55, green: 0.57, blue: 0.61)
    private let screenMaterial = Color(red: 0.16, green: 0.42, blue: 0.85)
    private let edgeColor     = Color(red: 0.30, green: 0.32, blue: 0.36)

    var body: some View {
        Canvas { ctx, size in
            let origin = CGPoint(x: size.width / 2, y: size.height * 0.58)
            let scale = min(size.width, size.height) / 420.0
            draw(ctx: ctx, origin: origin, scale: scale)
        }
        .frame(minWidth: 240, minHeight: 260)
    }

    private func draw(ctx: GraphicsContext, origin: CGPoint, scale: CGFloat) {
        let m = orientation.rotationMatrix
        let ce = cos(cameraElevation), se = sin(cameraElevation)

        // The attitude maps base-frame vectors into the world. In WORLD mode the
        // camera looks at the world, so we apply m. In DEVICE mode the camera is
        // bolted to the laptop, so we skip m and instead map world geometry back
        // into the base frame.
        // Display frame basis, expressed in the base frame. The lid rotates
        // about the hinge, so this depends on the lid angle but NOT on attitude.
        //   ex = along the hinge (screen right)
        //   ey = up the lid  (screen up)
        //   ez = out of the screen (toward the viewer)
        let lidFrame = MacBookModel.lidFrame(angleDegrees: lidAngle)
        let ex = lidFrame.right
        let ey = lidFrame.along
        let ez = lidFrame.normal
        let panelCentre = MacBookModel.displayPose(angleDegrees: lidAngle).centre

        @inline(__always) func dot(_ a: Vec3, _ b: Vec3) -> Double {
            a.x * b.x + a.y * b.y + a.z * b.z
        }
        /// Express a base-frame point in the display frame.
        @inline(__always) func toDisplay(_ p: Vec3) -> Vec3 {
            let d = p - panelCentre
            return Vec3(x: dot(d, ex), y: dot(d, ey), z: dot(d, ez))
        }

        // ── Camera model ──────────────────────────────────────────────────────
        // Two camera anchors behave differently under translation:
        //   World   — the camera is on the desk, so the laptop slides across a
        //             fixed grid. This is where displacement is visible.
        //   Device  — the camera is bolted to the laptop, so the laptop stays put
        //             and the world (grid) slides instead.
        //   Display — same, but anchored to the screen panel.
        // Expressed by subtracting the offset from world points in the moving
        // anchors: the laptop and camera then travel together.
        let cameraOffset: Vec3 = (mode == .world) ? Vec3() : worldOffset

        /// World point -> the frame the camera projects from.
        func toCamera(_ w: Vec3) -> (x: Double, y: Double, z: Double) {
            let d = w - cameraOffset
            switch mode {
            case .world:
                return (d.x, d.y, d.z)
            case .device:
                // world -> base is mᵀ·d
                return (m[0][0] * d.x + m[1][0] * d.y + m[2][0] * d.z,
                        m[0][1] * d.x + m[1][1] * d.y + m[2][1] * d.z,
                        m[0][2] * d.x + m[1][2] * d.y + m[2][2] * d.z)
            case .display:
                let b = Vec3(x: m[0][0] * d.x + m[1][0] * d.y + m[2][0] * d.z,
                             y: m[0][1] * d.x + m[1][1] * d.y + m[2][1] * d.z,
                             z: m[0][2] * d.x + m[1][2] * d.y + m[2][2] * d.z)
                let dsp = toDisplay(b)
                return (dsp.x, dsp.y, dsp.z)
            }
        }

        /// A point given in WORLD coordinates.
        func worldToView(_ w: Vec3) -> (x: Double, y: Double, z: Double) { toCamera(w) }

        func project(_ v: (x: Double, y: Double, z: Double)) -> CGPoint {
            let sy = v.y * se + v.z * ce
            let depth = v.y * ce - v.z * se
            // Mild perspective so nearer parts are slightly larger.
            let persp = 2600.0 / (2600.0 + depth)
            return CGPoint(x: origin.x + CGFloat(v.x * persp) * scale,
                           y: origin.y - CGFloat(sy * persp) * scale)
        }

        /// Base-frame point -> world (rotation + displacement) -> camera.
        func projectBase(_ p: Vec3) -> CGPoint {
            let w = Vec3(
                x: m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z + worldOffset.x,
                y: m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z + worldOffset.y,
                z: m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z + worldOffset.z
            )
            return project(toCamera(w))
        }

        func depthOf(_ p: Vec3) -> Double {
            let w = Vec3(
                x: m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z + worldOffset.x,
                y: m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z + worldOffset.y,
                z: m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z + worldOffset.z
            )
            let v = toCamera(w)
            return v.y * ce - v.z * se
        }

        func polygon(_ pts: [CGPoint]) -> Path {
            Path { q in
                q.move(to: pts[0])
                for r in pts.dropFirst() { q.addLine(to: r) }
                q.closeSubpath()
            }
        }

        // ── World grid ────────────────────────────────────────────────────────
        // Drawn on the world z = 0 plane (the desk). Cheap, but it is what makes
        // "where is the laptop in space" legible at all.
        var i = -gridHalf
        while i <= gridHalf {
            for axis in 0..<2 {
                let a: Vec3 = axis == 0
                    ? Vec3(x: i, y: -gridHalf, z: 0)
                    : Vec3(x: -gridHalf, y: i, z: 0)
                let b: Vec3 = axis == 0
                    ? Vec3(x: i, y: gridHalf, z: 0)
                    : Vec3(x: gridHalf, y: i, z: 0)
                var line = Path()
                line.move(to: project(worldToView(a)))
                line.addLine(to: project(worldToView(b)))
                let isAxis = abs(i) < 0.001
                ctx.stroke(line, with: .color(Color.secondary.opacity(isAxis ? 0.55 : 0.18)),
                           lineWidth: isAxis ? 1.6 : 1)
            }
            i += gridStep
        }

        // ── Displacement trail ────────────────────────────────────────────────
        // Positions are world metres relative to the last rest anchor; the model
        // is in millimetres, so scale by 1000. Drawn before the solids so the
        // laptop sits on top of it.
        if trail.count > 1 {
            var path = Path()
            for (i, p) in trail.enumerated() {
                let pt = project(worldToView(Vec3(x: p.x * 1000, y: p.y * 1000, z: 0)))
                if i == 0 { path.move(to: pt) } else { path.addLine(to: pt) }
            }
            ctx.stroke(path, with: .color(Color.orange.opacity(0.85)), lineWidth: 2)

            // Mark the current offset with a filled dot.
            if let last = trail.last {
                let pt = project(worldToView(Vec3(x: last.x * 1000, y: last.y * 1000, z: 0)))
                ctx.fill(Path(ellipseIn: CGRect(x: pt.x - 4, y: pt.y - 4, width: 8, height: 8)),
                         with: .color(Color.orange))
            }
        }

        // ── Solids ────────────────────────────────────────────────────────────
        struct Face {
            let pts: [Vec3]
            let depth: Double
            let fill: Color
            let isPanel: Bool
        }

        func faces(for corners: [Vec3], top: Color, side: Color, back: Color) -> [Face] {
            // Ring order from Geometry.swift: 0..3 bottom, 4..7 top
            let idx: [(Int, Int, Int, Int, Color)] = [
                (0, 1, 2, 3, side),   // bottom
                (4, 5, 6, 7, top),    // top
                (0, 1, 5, 4, back),   // front edge
                (1, 2, 6, 5, side),   // right
                (2, 3, 7, 6, back),   // back edge
                (3, 0, 4, 7, side),   // left
            ]
            return idx.map { q in
                let pts = [corners[q.0], corners[q.1], corners[q.2], corners[q.3]]
                let d = pts.map(depthOf).reduce(0, +) / 4
                return Face(pts: pts, depth: d, fill: q.4, isPanel: false)
            }
        }

        var all: [Face] = []
        all += faces(for: MacBookModel.baseCorners(),
                     top: topMaterial, side: sideMaterial, back: backMaterial)
        all += faces(for: MacBookModel.lidCorners(angleDegrees: lidAngle),
                     top: backMaterial, side: sideMaterial, back: topMaterial)

        // Painter's algorithm: farthest first.
        all.sort { $0.depth > $1.depth }
        for f in all {
            let p = polygon(f.pts.map(projectBase))
            ctx.fill(p, with: .color(f.fill))
            ctx.stroke(p, with: .color(edgeColor.opacity(0.75)), lineWidth: 1)
        }

        // ── Display panel on the lid ───────────────────────────────────────────
        let panel = MacBookModel.displayCorners(angleDegrees: lidAngle)
        let panelPath = polygon(panel.map(projectBase))
        ctx.fill(panelPath, with: .color(screenMaterial))
        ctx.stroke(panelPath, with: .color(Color.white.opacity(0.35)), lineWidth: 1)
        // A dark stripe so the screen reads as glass rather than a flat card.
        var notch = Path()
        let a = panel[2], b = panel[3]
        let mid = Vec3(x: (a.x + b.x) / 2, y: (a.y + b.y) / 2, z: (a.z + b.z) / 2)
        let toNotch = Vec3(x: (mid.x - a.x) * 0.18, y: (mid.y - a.y) * 0.18, z: (mid.z - a.z) * 0.18)
        let nA = Vec3(x: mid.x - toNotch.x, y: mid.y - toNotch.y, z: mid.z - toNotch.z)
        let nB = Vec3(x: mid.x + toNotch.x, y: mid.y + toNotch.y, z: mid.z + toNotch.z)
        notch.move(to: projectBase(nA))
        notch.addLine(to: projectBase(nB))
        ctx.stroke(notch, with: .color(Color.black.opacity(0.55)), lineWidth: 4)

        // ── Hinge axis ────────────────────────────────────────────────────────
        let hinge = MacBookModel.hingeOrigin
        let hw = MacBookModel.bodyWidth / 2
        var hingePath = Path()
        hingePath.move(to: projectBase(Vec3(x: -hw, y: hinge.y, z: hinge.z)))
        hingePath.addLine(to: projectBase(Vec3(x: hw, y: hinge.y, z: hinge.z)))
        ctx.stroke(hingePath, with: .color(Color.orange), lineWidth: 3)

        // ── Gravity ───────────────────────────────────────────────────────────
        // World-down is −z in the world. Express it in whichever frame the
        // camera is using, so the arrow always means "this way is down".
        let downBase = Vec3(x: -m[2][0], y: -m[2][1], z: -m[2][2])
        let gBase: Vec3
        switch mode {
        case .world:
            gBase = Vec3(x: 0, y: 0, z: -1)
        case .device:
            gBase = downBase
        case .display:
            // base -> display (direction only, no translation)
            gBase = Vec3(x: dot(downBase, ex), y: dot(downBase, ey), z: dot(downBase, ez))
        }

        // Arrow drawn at a fixed screen length so it stays readable at any
        // attitude; direction is what carries the information.
        let gOrigin: Vec3 = mode == .display
            ? Vec3(x: 0, y: -120, z: 10)     // below the panel
            : Vec3(x: 0, y: 0, z: 40)
        let gTip = Vec3(x: gBase.x * 200, y: gBase.y * 200, z: gBase.z * 200 + 40)
        let pa = projectBase(gOrigin)
        let pb = projectBase(gTip)
        let rawDx = pb.x - pa.x, rawDy = pb.y - pa.y
        let rawLen = max((rawDx * rawDx + rawDy * rawDy).squareRoot(), 0.001)
        let ux = rawDx / rawLen, uy = rawDy / rawLen
        let arrowLen: CGFloat = 58
        let tip = CGPoint(x: pa.x + ux * arrowLen, y: pa.y + uy * arrowLen)
        var g = Path()
        g.move(to: pa)
        g.addLine(to: tip)
        ctx.stroke(g, with: .color(Color.green), lineWidth: 2.6)

        let perpX = -uy, perpY = ux
        var head = Path()
        head.move(to: tip)
        head.addLine(to: CGPoint(x: tip.x - ux * 12 + perpX * 6, y: tip.y - uy * 12 + perpY * 6))
        head.move(to: tip)
        head.addLine(to: CGPoint(x: tip.x - ux * 12 - perpX * 6, y: tip.y - uy * 12 - perpY * 6))
        ctx.stroke(head, with: .color(Color.green), lineWidth: 2.6)

        // ── Origin marker ─────────────────────────────────────────────────────
        let o = projectBase(Vec3())
        ctx.fill(Path(ellipseIn: CGRect(x: o.x - 3, y: o.y - 3, width: 6, height: 6)),
                 with: .color(Color.orange))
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
        HStack(spacing: 6) {
            Text(label)
                .font(.system(size: 11, weight: .medium, design: .monospaced))
                .foregroundStyle(Color.secondary)
                .lineLimit(1)
            Spacer(minLength: 4)
            Text(value)
                .font(.system(size: 11.5, weight: .semibold, design: .monospaced))
                .foregroundStyle(tint)
                .lineLimit(1)
                .minimumScaleFactor(0.85)
        }
        .frame(height: 15)          // fixed so 31 rows fit any window height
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
        .frame(minWidth: 980, idealWidth: 1040, minHeight: 640, idealHeight: 720)
        .onAppear {
            model.start()
            // macOS restores the last window state, which may be "minimized".
            // Deminiaturize after the window exists (doing this before creation
            // breaks SwiftUI's WindowGroup).
            for delay in [0.05, 0.3, 0.8] {
                DispatchQueue.main.asyncAfter(deadline: .now() + delay) {
                    for window in NSApp.windows where window.canBecomeMain {
                        if window.isMiniaturized { window.deminiaturize(nil) }
                        window.makeKeyAndOrderFront(nil)
                    }
                }
            }
        }
        .onDisappear { model.stop() }
        .onReceive(NotificationCenter.default.publisher(for: .macIMUWillTerminate)) { _ in
            model.stop()
        }
    }

    private var devicePane: some View {
        VStack(spacing: 8) {
            MacBookModelView(orientation: model.orientation,
                             lidAngle: model.lidAngle ?? 105,
                             mode: model.anchorMode,
                             trail: model.trail,
                             worldOffset: Vec3(x: model.odometry.position.x * 1000,
                                               y: model.odometry.position.y * 1000,
                                               z: 0))
            Text("orange = hinge · blue = display · green = gravity")
                .font(.system(size: 10))
                .foregroundStyle(Color.secondary)
        }
        .padding(14)
        .frame(minWidth: 280)
    }

    private var numbersPane: some View {
        VStack(alignment: .leading, spacing: 8) {
            ScrollView(.vertical, showsIndicators: true) {
                VStack(alignment: .leading, spacing: 4) {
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
                    group("DISPLAY POSE (anchor frame)") {
                        ReadoutRow(label: "centre mm",
                                   value: model.poseCentreText,
                                   tint: Color.accentColor)
                        ReadoutRow(label: "normal", value: model.poseNormalText)
                        ReadoutRow(label: "lean", value: model.poseLeanText)
                        ReadoutRow(label: "facing yaw", value: model.poseYawText)
                        ReadoutRow(label: "hinge→centre", value: model.poseDistanceText)
                    }
                    group("ODOMETRY (ZUPT)") {
                        ReadoutRow(label: "offset",
                                   value: String(format: "%.1f, %.1f, %.1f cm",
                                                 model.odometry.position.x * 100,
                                                 model.odometry.position.y * 100,
                                                 model.odometry.position.z * 100),
                                   tint: model.odometry.atRest ? Color.secondary : Color.orange)
                        ReadoutRow(label: "speed", value: String(format: "%.2f m/s", model.odometry.speed))
                        ReadoutRow(label: "state",
                                   value: model.odometryStateText,
                                   tint: model.odometry.atRest ? Color.green : Color.orange)
                        ReadoutRow(label: "recentre in",
                                   value: model.odometryRecentreText,
                                   tint: Color.secondary)
                        ReadoutRow(label: "bursts", value: "\(model.odometry.bursts)")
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
            Button(model.anchorMode.rawValue) { model.cycleAnchor() }
                .controlSize(.small)
                .help(model.anchorHelp)
            Button("Recalibrate") { model.recalibrate() }
                .controlSize(.small)
            Button("Quit") { NSApplication.shared.terminate(nil) }
                .controlSize(.small)
            Circle()
                .fill(model.stateTint)
                .frame(width: 9, height: 9)
        }
        .padding(.horizontal, 14)
        .padding(.vertical, 6)
    }

    @ViewBuilder
    private func group<Content: View>(_ title: String, @ViewBuilder content: () -> Content) -> some View {
        VStack(alignment: .leading, spacing: 1) {
            Text(title)
                .font(.system(size: 8, weight: .bold))
                .foregroundStyle(Color.secondary.opacity(0.7))
            content()
        }
        .padding(.horizontal, 7)
        .padding(.vertical, 3)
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
    @Published var anchorMode: AnchorMode = .device
    @Published var displayPose: DisplayPose? = nil
    @Published var odometry = OdometrySample()
    @Published var trail: [Vec3] = []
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

    func cycleAnchor() {
        switch anchorMode {
        case .world:   anchorMode = .device
        case .device:  anchorMode = .display
        case .display: anchorMode = .world
        }
    }

    var anchorHelp: String {
        switch anchorMode {
        case .world:
            return "Camera fixed to the desk — the laptop moves against a fixed reference"
        case .device:
            return "Camera fixed to the laptop body — the world swings around it"
        case .display:
            return "Camera fixed to the screen panel — the panel is the origin"
        }
    }

    /// What the odometry is doing right now, in words.
    var odometryStateText: String {
        let o = odometry
        if !o.atRest {
            return String(format: "MOVING · peak %.1f cm", max(o.burstPeak, o.distance) * 100)
        }
        if o.distance < 0.0005 {
            return String(format: "AT REST %.1fs", o.stillFor)
        }
        return String(format: "HOLDING %.1f cm", o.distance * 100)
    }

    /// Countdown until a sustained rest recentres the origin.
    var odometryRecentreText: String {
        let o = odometry
        guard o.atRest else { return "—" }
        let remaining = 5.0 - o.stillFor
        if remaining <= 0 { return "recentred" }
        return String(format: "%.1fs", remaining)
    }

    // MARK: Display pose text

    var poseCentreText: String {
        guard let p = displayPose else { return "—" }
        return String(format: "%.0f, %.0f, %.0f", p.centre.x, p.centre.y, p.centre.z)
    }

    var poseNormalText: String {
        guard let p = displayPose else { return "—" }
        return String(format: "%.3f, %.3f, %.3f", p.normal.x, p.normal.y, p.normal.z)
    }

    var poseLeanText: String {
        guard let p = displayPose else { return "—" }
        return String(format: "%+.1f°", p.leanFromVertical)
    }

    var poseYawText: String {
        guard let p = displayPose else { return "—" }
        return String(format: "%+.1f°", p.facingYaw)
    }

    var poseDistanceText: String {
        guard let p = displayPose else { return "—" }
        return String(format: "%.0f mm", p.hingeToCentre)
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
        odometry = reading.odometry
        trail = reading.trail
        if let lid = reading.lidAngle, reading.accelCount > 0 {
            displayPose = DisplayPose.compute(orientation: reading.orientation, lidAngle: lid)
        }
        accelCount = reading.accelCount
        gyroCount = reading.gyroCount
        accelTrace = stream.accelTrace
        gyroTrace = stream.gyroTrace
    }
}
