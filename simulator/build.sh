#!/bin/bash
set -eu
cd "$(dirname "$0")"
mode=${1:-mac}
case "$mode" in mac|web) ;; *) echo "用法: ./build.sh [mac|web]" >&2; exit 2;; esac
cargo build --locked --release --lib --target wasm32-unknown-unknown --target-dir target
mkdir -p dist
python3 - <<'PY'
from pathlib import Path
import base64
src=Path("ui/index.html").read_text()
wasm=Path("target/wasm32-unknown-unknown/release/sweep_sim.wasm").read_bytes()
Path("dist/index.html").write_text(src.replace("__WASM_BASE64__",base64.b64encode(wasm).decode()))
PY
echo "Web: $(pwd)/dist/index.html"
if [ "$mode" = mac ]; then
    contents=dist/SweepLab.app/Contents
    mkdir -p "$contents/MacOS" "$contents/Resources"
    cp dist/index.html "$contents/Resources/"
    cp ui/Info.plist "$contents/"
    swiftc -O ui/Mac.swift -o "$contents/MacOS/SweepLab"
    codesign --force --sign - dist/SweepLab.app
    echo "Mac: open $(pwd)/dist/SweepLab.app"
fi
