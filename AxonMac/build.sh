#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
work="$(mktemp -d)"
export CLANG_MODULE_CACHE_PATH="${SWIFT_MODULE_CACHE:-$work/cache}"
core=(USB.swift Protocol.swift Firmware.swift)
if [[ "${1:-}" == diagnose ]]; then
    swiftc USB.swift Protocol.swift Diagnostics/main.swift -o "$work/diagnose"
    "$work/diagnose"
    exit
fi
if [[ "${1:-}" == test ]]; then
    swiftc "${core[@]}" Tests/main.swift -o "$work/tests"
    "$work/tests"
    exit
fi
app="${1:-$PWD/dist}/Axon MK2 Mac.app"
mkdir -p "$app/Contents/MacOS" "$app/Contents/Resources" "$work/AppIcon.iconset"
cp Packaging/Info.plist "$app/Contents/"
swiftc -O -parse-as-library -target arm64-apple-macos26.0 "${core[@]}" App.swift -o "$app/Contents/MacOS/AxonMK2"
swiftc Packaging/Icon.swift -o "$work/icon"
"$work/icon" "$work/AppIcon.iconset" "$app/Contents/Resources/AppIcon.icns"
codesign --force --sign - "$app"
codesign --verify --strict "$app"
echo "$app"
