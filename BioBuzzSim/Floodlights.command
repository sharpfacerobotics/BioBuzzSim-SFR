#!/bin/sh
set -eu
cd "$(dirname "$0")"
export PATH="$PWD/.tools/node/bin:$PATH"
python3 assets/build_lit_viewer.py
runtime="$PWD/.tools/floodlight-runtime"
electron="$runtime/node_modules/electron/dist/Electron.app/Contents/MacOS/Electron"
if [ ! -x "$electron" ]; then
    echo "Setting up the local AdvantageScope runtime for the first launch..."
    mkdir -p "$runtime"
    npm install --prefix "$runtime" --no-audit --no-fund --no-save electron@39.2.7
fi
unset ELECTRON_RUN_AS_NODE
exec "$electron" "$PWD/build/lit-viewer" "$@"
