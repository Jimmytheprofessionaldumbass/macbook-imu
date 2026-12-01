#!/bin/bash
# build.sh — build MacIMULive.app (single-file SwiftUI app, no dependencies).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APP="$HERE/build/MacIMULive.app"
BUILD_DIR="$HERE/build"

rm -rf "$APP"
mkdir -p "$APP/Contents/MacOS" "$APP/Contents/Resources"

echo "==> compiling"
xcrun swiftc -O \
    -target arm64-apple-macos13.0 \
    -framework SwiftUI -framework IOKit -framework CoreFoundation \
    -o "$APP/Contents/MacOS/MacIMULive" \
    "$HERE/Sources/IMU.swift" \
    "$HERE/Sources/Geometry.swift" \
    "$HERE/Sources/Odometry.swift" \
    "$HERE/Sources/ContentView.swift" \
    "$HERE/Sources/MacIMULiveApp.swift"

cat > "$APP/Contents/Info.plist" <<'PLIST'
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>CFBundleExecutable</key><string>MacIMULive</string>
    <key>CFBundleIdentifier</key><string>com.claw.macimu.live</string>
    <key>CFBundleName</key><string>MacIMULive</string>
    <key>CFBundleDisplayName</key><string>MacBook IMU</string>
    <key>CFBundlePackageType</key><string>APPL</string>
    <key>CFBundleShortVersionString</key><string>1.0</string>
    <key>CFBundleVersion</key><string>1</string>
    <key>LSMinimumSystemVersion</key><string>13.0</string>
    <key>NSHighResolutionCapable</key><true/>
    <key>NSSupportsAutomaticGraphicsSwitching</key><true/>
    <key>NSQuitAlwaysKeepsWindows</key><false/>
</dict>
</plist>
PLIST

echo "==> built $APP"
echo "    run: open $APP"
