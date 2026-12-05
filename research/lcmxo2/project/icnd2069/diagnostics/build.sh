#!/usr/bin/env bash
set -euo pipefail
project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
outdir="${1:-$(mktemp -d "${TMPDIR:-/tmp}/icnd2069-cpld-diagnostics.XXXXXX")}"
mkdir -p "$outdir/rtl"
outdir="$(cd -- "$outdir" && pwd)"
if [[ "$outdir" == "$project" ]]; then
    echo "Diagnostic output must be separate from the normal CPLD project." >&2
    exit 2
fi
# Reuse the standard synthesis, routing and bitstream scripts.
cp "$project/build.sh" "$project/synth.sh" "$project/board.lpf" "$outdir/"
cp "$project/rtl/decoder.sv" "$outdir/rtl/"
cp "$project/diagnostics/main.sv" "$project/diagnostics/select_address.sv" "$outdir/rtl/"
export PATH="$project/../../toolchain/install/bin:$PATH"
bash "$outdir/build.sh"
