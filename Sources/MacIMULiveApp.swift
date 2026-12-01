// MacIMULiveApp.swift — entry point.
//
// Modes:
//   normal      — the live dashboard window.
//   --selftest  — headless: open the IMU, print readings for a few seconds, exit.
//   --background— launch the window without pulling focus away from the user.

import SwiftUI

@main
struct MacIMULiveApp: App {
    @NSApplicationDelegateAdaptor(AppDelegate.self) var delegate

    init() {
        // macOS restores whatever window state was last saved, including
        // "minimized". This app is launched to be looked at, so drop the saved
        // state before the window is restored.
        if !CommandLine.arguments.contains("--selftest") {
            let saved = ("~/Library/Saved Application State/com.claw.macimu.live.savedState" as NSString).expandingTildeInPath
            try? FileManager.default.removeItem(atPath: saved)
        }
    }

    var body: some Scene {
        WindowGroup("MacBook IMU") {
            ContentView()
        }
        .defaultSize(width: 1060, height: 820)
        .windowResizability(.contentSize)
        .commands {
            CommandGroup(replacing: .newItem) {}
        }
    }
}

final class AppDelegate: NSObject, NSApplicationDelegate {
    func applicationDidFinishLaunching(_ notification: Notification) {
        if CommandLine.arguments.contains("--selftest") {
            runSelfTest()
            return
        }
        NSApp.setActivationPolicy(.regular)
        if !CommandLine.arguments.contains("--background") {
            NSApp.activate(ignoringOtherApps: true)
        }
    }

    func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool {
        true
    }

    /// Make sure the sensor hub is told to stop streaming before we exit.
    /// Closing the window runs ContentView.onDisappear, but Cmd-Q or a system
    /// shutdown does not — and a left-running IMU drains battery for nothing.
    func applicationWillTerminate(_ notification: Notification) {
        NotificationCenter.default.post(name: .macIMUWillTerminate, object: nil)
    }

    /// Headless verification of the SPU HID path: wake the sensors, collect
    /// samples, print a summary, then exit. Exit code 0 = data received.
    private func runSelfTest() {
        print("macimu-live selftest")
        let stream = IMUStream()
        stream.start()

        let deadline = Date().addingTimeInterval(4.0)
        while Date() < deadline {
            usleep(100_000)
        }

        let reading = stream.currentReading
        let euler = reading.orientation.euler
        print("state:        \(stream.currentState)")
        print("accel samples: \(reading.accelCount)")
        print("gyro samples:  \(reading.gyroCount)")
        print(String(format: "accel:         x=%+.4f y=%+.4f z=%+.4f g   |a|=%.4f g", reading.accel.x, reading.accel.y, reading.accel.z, reading.accel.magnitude))
        print(String(format: "gyro:          x=%+.3f y=%+.3f z=%+.3f deg/s", reading.gyro.x, reading.gyro.y, reading.gyro.z))
        print(String(format: "bias:          x=%+.3f y=%+.3f z=%+.3f deg/s", reading.bias.x, reading.bias.y, reading.bias.z))
        print(String(format: "orientation:   roll=%+.2f pitch=%+.2f yaw=%+.2f", euler.roll, euler.pitch, euler.yaw))
        print(String(format: "rates:         accel=%.0f Hz  gyro=%.0f Hz", reading.accelRate, reading.gyroRate))
        print(String(format: "temperature:   %.2f C", reading.temperature))

        stream.stop()

        let ok = reading.accelCount > 0 && reading.gyroCount > 0
        print(ok ? "SELFTEST OK" : "SELFTEST FAILED (no samples)")
        exit(ok ? 0 : 2)
    }
}

extension Notification.Name {
    static let macIMUWillTerminate = Notification.Name("macIMUWillTerminate")
}
