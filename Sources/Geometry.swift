// Geometry.swift — a dimensional model of the MacBook Air M2 13.6", so the
// visualizer can draw a real lid at a real hinge angle, and so we can compute
// where the display panel actually is in space.
//
// ── Coordinate frames ────────────────────────────────────────────────────────
//
// BASE FRAME (used for all model geometry; units are millimetres):
//     +x → right
//     +y → toward the hinge / back of the base (away from the user)
//     +z → up, out of the keyboard surface
//   Origin = centre of the bottom face (the desk), mid-width.
//
// DEVICE FRAME (what the IMU reports in):
//   Same axes, with one caveat documented in FRAMEWORK.md: at rest on a desk the
//   accelerometer reads ≈ (0, 0, −0.99) g, i.e. raw +z points DOWN through the
//   base. The attitude filter is fed raw values and produces a quaternion that,
//   applied to BASE-frame geometry, renders correctly (gravity draws downward).
//   The sign convention only matters for gravity removal in the displacement
//   maths — see FRAMEWORK.md §5.
//
// ── Dimensions (Apple spec + one teardown measurement) ───────────────────────
//   Body:            304.1 × 215.0 × 11.3 mm (closed)
//   Active display:  290.0 × 188.5 mm (measured), 2560×1664 px @ 224 ppi
//   Hinge:           full width, at the back edge, top of the base
//   Lid / base thickness split is approximate (11.3 total does not divide evenly
//   because the lid nests over the base).

import Foundation

enum MacBookModel {
    // MARK: Body
    static let bodyWidth: Double = 304.1       // x
    static let bodyDepth: Double = 215.0       // y
    static let closedThickness: Double = 11.3  // z

    /// The base is the thicker half; the lid is a thin shell.
    static let baseThickness: Double = 8.0
    static let lidThickness: Double = 3.3

    // MARK: Display
    static let displayWidth: Double = 290.0
    static let displayHeight: Double = 188.5
    static let displayPixels = (w: 2560, h: 1664)
    static let pixelsPerInch: Double = 224

    /// Where the hinge axis sits in the base frame: the top-back edge.
    static var hingeOrigin: Vec3 {
        Vec3(x: 0, y: bodyDepth / 2, z: baseThickness / 2)
    }

    /// Distance from the hinge axis to the far edge of the lid.
    /// When closed the lid exactly covers the base, so it is the base depth.
    static let lidLength: Double = bodyDepth

    // MARK: Lid frame

    /// Orientation of the lid at a given angle, expressed in the base frame.
    ///
    /// `angle` is the lid-angle sensor reading in degrees:
    ///   0   → closed (lid lying on the keyboard)
    ///   90  → vertical
    ///   180 → fully open, flat, behind the hinge
    ///
    /// Returns three orthonormal unit vectors:
    ///   `along`  from hinge toward the far (top) edge of the lid
    ///   `normal` out of the display surface, i.e. toward the viewer
    ///   `right`  along the hinge (+x)
    static func lidFrame(angleDegrees: Double) -> (along: Vec3, normal: Vec3, right: Vec3) {
        let t = angleDegrees * .pi / 180
        // Closed: along = (0, −1, 0) pointing forward over the keyboard.
        // Vertical: along = (0, 0, 1). Open past 90 leans back (+y).
        let along = Vec3(x: 0, y: -cos(t), z: sin(t))
        // Screen faces the user: at 90° that is −y; closed it faces down (−z).
        let normal = Vec3(x: 0, y: -sin(t), z: -cos(t))
        let right = Vec3(x: 1, y: 0, z: 0)
        return (along, normal, right)
    }

    /// Corner positions of the active display area in the base frame.
    ///
    /// The panel sits on the inner face of the lid, inset from the lid edges and
    /// pushed off the surface by `standoff` millimetres so it never z-fights.
    static func displayCorners(angleDegrees: Double, standoff: Double = 0.6) -> [Vec3] {
        let f = lidFrame(angleDegrees: angleDegrees)
        let hinge = hingeOrigin

        // Centre of the panel, measured up the lid from the hinge.
        // The panel is not centred on the lid: there is a chin at the bottom
        // (hinge end) and a thin bezel at the top, so the panel centre sits a
        // little above the geometric centre of the lid.
        let panelCentreAlong = lidLength * 0.52
        let centre = hinge
            + f.along.scaled(panelCentreAlong)
            + f.normal.scaled(standoff)

        let hw = displayWidth / 2
        let hh = displayHeight / 2
        let r = f.right.scaled(hw)
        let u = f.along.scaled(hh)

        // Order: bottom-right, bottom-left, top-left, top-right (as seen by the
        // viewer), so the quad winds correctly for the renderer.
        return [
            centre + r - u,
            centre - r - u,
            centre - r + u,
            centre + r + u,
        ]
    }

    /// Centre and outward normal of the display, in the base frame.
    static func displayPose(angleDegrees: Double) -> (centre: Vec3, normal: Vec3) {
        let f = lidFrame(angleDegrees: angleDegrees)
        let centre = hingeOrigin
            + f.along.scaled(lidLength * 0.52)
            + f.normal.scaled(0.6)
        return (centre, f.normal)
    }

    // MARK: Base geometry

    /// Eight corners of the base slab in the base frame.
    static func baseCorners() -> [Vec3] {
        let hw = bodyWidth / 2
        let hd = bodyDepth / 2
        let hz = baseThickness / 2
        // Index order matches the renderer's expectation:
        //   0..3 bottom (z = −hz), 4..7 top (z = +hz)
        return [
            Vec3(x: -hw, y: -hd, z: -hz), Vec3(x: hw, y: -hd, z: -hz),
            Vec3(x: hw, y: hd, z: -hz), Vec3(x: -hw, y: hd, z: -hz),
            Vec3(x: -hw, y: -hd, z: hz), Vec3(x: hw, y: -hd, z: hz),
            Vec3(x: hw, y: hd, z: hz), Vec3(x: -hw, y: hd, z: hz),
        ]
    }

    /// Eight corners of the lid slab, hinged at `angle`.
    ///
    /// In the lid's own frame the slab spans:
    ///   along  l ∈ [0, lidLength]
    ///   right  r ∈ [−w/2, +w/2]
    ///   normal n ∈ [−lidThickness, 0]   (the shell sits behind the display)
    static func lidCorners(angleDegrees: Double) -> [Vec3] {
        let f = lidFrame(angleDegrees: angleDegrees)
        let hinge = hingeOrigin
        let hw = bodyWidth / 2
        // Must match baseCorners()'s winding: a proper ring per layer, or the
        // faces render as bow-ties.
        //   layer 0 (n = −lidThickness): indices 0..3
        //   layer 1 (n = 0):             indices 4..7
        // Ring order per layer: (−r, near), (+r, near), (+r, far), (−r, far)
        let ring: [(Double, Double)] = [(-hw, 0), (hw, 0), (hw, lidLength), (-hw, lidLength)]
        var corners: [Vec3] = []
        for n in [-lidThickness, 0.0] {
            for (r, l) in ring {
                corners.append(
                    hinge + f.along.scaled(l) + f.right.scaled(r) + f.normal.scaled(n)
                )
            }
        }
        return corners
    }
}


// MARK: - Display pose in an anchor frame

/// Where the display panel actually is, expressed in the **anchor frame**.
///
/// The anchor frame is the device's own pose at the moment the attitude filter
/// was seeded (start-up or Recalibrate). Everything here is an exact rigid-body
/// transform: `world = R(attitude) · base`, so it does not drift.
///
/// It is *not* a global position: without solving displacement (issue #1) we
/// cannot know how far the anchor itself has moved. Translating the laptop does
/// not change these numbers — only rotating it does. That is the honest limit,
/// and it is what makes this useful: it is the pose, exactly.
struct DisplayPose {
    /// Panel centre in millimetres, anchor frame.
    var centre: Vec3
    /// Unit normal of the panel, pointing out of the screen toward the viewer.
    var normal: Vec3
    /// The four panel corners, anchor frame (bottom-right, bottom-left,
    /// top-left, top-right as seen by the viewer).
    var corners: [Vec3]
    /// Hinge axis in the same frame.
    var hinge: Vec3

    /// Lean of the screen surface from vertical, degrees.
    /// 0 = upright (normal horizontal), +90 = flat facing the ceiling.
    var leanFromVertical: Double {
        asin(max(-1, min(1, normal.z))) * 180 / .pi
    }

    /// Compass-style yaw of the screen's outward direction in the anchor frame,
    /// degrees: 0 = normal points toward +x (right), 90 = toward +y (back).
    var facingYaw: Double {
        atan2(normal.y, normal.x) * 180 / .pi
    }

    /// Distance from the hinge axis to the panel centre, millimetres.
    var hingeToCentre: Double {
        (centre - hinge).magnitude
    }

    /// Build the pose for a given attitude and lid angle.
    static func compute(orientation: Quaternion, lidAngle: Double) -> DisplayPose {
        let m = orientation.rotationMatrix
        func toWorld(_ v: Vec3) -> Vec3 {
            Vec3(
                x: m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
                y: m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
                z: m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z
            )
        }

        let pose = MacBookModel.displayPose(angleDegrees: lidAngle)
        return DisplayPose(
            centre: toWorld(pose.centre),
            normal: toWorld(pose.normal),
            corners: MacBookModel.displayCorners(angleDegrees: lidAngle).map(toWorld),
            hinge: toWorld(MacBookModel.hingeOrigin)
        )
    }
}
