#!/usr/bin/env python3
"""Verify real DMA buffers using the same build.rs JSON parser as firmware.

Run cargo build --release --locked first. Does not change config.py or hardware.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import struct
import tempfile
from config_env import load_config

ROOT = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--config", type=Path, default=ROOT / "config.py")
config = load_config(parser.parse_args().config)
builders = list((ROOT / "target/release/build").glob("icnd2069-demo-*/build-script-build"))
if not builders:
    raise SystemExit("Run cargo build --release --locked first")
builder = max(builders, key=lambda p: p.stat().st_mtime)
clean_env = {k: v for k, v in os.environ.items() if not k.startswith("ICND2069_")}


def run(command, **kwargs):
    result = subprocess.run(command, text=True, capture_output=True, **kwargs)
    if result.returncode:
        raise RuntimeError(result.stdout + result.stderr)
    return result.stdout


with tempfile.TemporaryDirectory(prefix="icnd2069-timing-check-") as temp:
    temp = Path(temp)
    binary = str(temp / "check")
    def build_env(settings):
        (temp / "config.json").write_text(json.dumps(settings))
        output = run([str(builder)], env=clean_env | {
            "ICND2069_CONFIG_PATH": str(temp / "config.json"), "OUT_DIR": str(temp)})
        fields = {}
        for line in output.splitlines():
            if line.startswith("cargo:rustc-env="):
                key, value = line.removeprefix("cargo:rustc-env=").split("=", 1)
                fields[key] = value
        return clean_env | fields

    def check(settings, live=None):
        # Scenario overrides use physical geometry; raw mode expresses them
        # through 02/03 instead of re-enabling automatic register overrides.
        if "regs" in settings:
            settings = dict(settings)
            settings["regs"] = dict(settings["regs"])
            if "regs_high_level" in settings:
                settings["regs_high_level"] = dict(settings["regs_high_level"])
            for key, address in [("lines", "0x02"), ("scan_repeats", "0x03")]:
                if key in settings:
                    settings["regs"][address] = f"0x{settings.pop(key) - 1:02X}"
                    settings.get("regs_high_level", {}).pop(key, None)
            settings.pop("keep_scan_time", None)
        env = build_env(settings)
        if live:
            env |= {"ICND2069_TEST_LIVE_LAYOUT": "1", "TEST_LIVE_POINT": live}
        run(["rustc", "--edition=2021", "-O", str(ROOT / "tools/check_timing.rs"),
             "-o", binary], env=env)
        print(run([binary], env=env).strip(), flush=True)

    reference = dict(en_start=15, gray_start=732, row_start=28,
                     gray_word_gap=8, gray_row_gap=1, row_period=81, frame_tail=430)
    current = config | {"timing": config.get("timing", reference)}
    check(current)
    for controls in [
        {"rt5990_bk_high": 12, "rt5990_shift": 3},
        {"rt5990_bk_high": 81, "rt5990_shift": -40},
        {"rt5990_bk_high": 1, "rt5990_shift": 80, "line_shit": 53},
        {"rt5990_bk_high": 12, "rt5990_shift": -80, "line_shit": -53},
    ]:
        check(current | controls)
    # Geometry variations below include one scan line; exercise their baseline.
    current = {k: v for k, v in current.items() if k not in ("line_rshit", "line_rshift", "line_shit")}
    unshifted = {k: v for k, v in current.items() if k not in ("pattern_rshift", "pattern_rshit")}
    for pattern, shift in (("diagonal", 1), ("diagonal_rev", 1), ("col_29", 31)):
        shifted = unshifted | {"board": "direct", "chains": 2, "pattern": pattern,
                               "pattern_rshift": shift, "repeat_latch": {"repeat_latch_gap": 1}}
        check(shifted)
        shifted.pop("repeat_latch")
        check(shifted)
    point = unshifted | {"board": "direct", "chains": 2, "pattern": "point_29_15",
                         "lines": 16, "repeat_latch": {"repeat_latch_gap": 1}}
    check(point)
    point.pop("repeat_latch")
    check(point | {"pattern_rshift": 1})
    check(current | {"repeat_latch": {"repeat_latch_gap": 1},
                     "timing": reference | {"gray_start": 30}})
    check(current | {"row_on_cfg": True, "pattern": "diagonal_rev"})
    check(current | {"disable_rt5990": True})
    full = {k: v for k, v in current.items() if k != "repeat_latch"}
    check(full)
    for board in ("hdl", "dev", "direct"):
        for latch in (False, True):
            case = current | {"board": board, "chains": 2, "cfg_chains": 2,
                              "lines": 16, "scan_repeats": 1,
                              "pattern": "diagonal_rev"}
            if not latch:
                case.pop("repeat_latch", None)
            check(case)
    # Exact serial reference timing, on host only: 8 chains × 40 rows × 64 scans.
    check(full | {"board": "direct", "chains": 8, "cfg_chains": 8,
                  "lines": 40, "scan_repeats": 64, "keep_scan_time": False,
                  "timing": reference, "pattern": "diagonal"})
    # Every timing parameter differs: ensure values are consumed, not hardcoded.
    altered = dict(en_start=21, gray_start=900, row_start=40,
                   gray_word_gap=3, gray_row_gap=5, row_period=97, frame_tail=510)
    check(full | {"timing": altered})
    kept = {k: v for k, v in current.items() if k not in ("regs", "regs_high_level")}
    check(kept | {"timing": altered, "scan_repeats": 1, "keep_scan_time": True, "disable_rt5990": True})
    check(full | {"lines": 1, "scan_repeats": 1, "pattern": "point_0_0"})
    for settings in (current, full):
        check(settings | {"board": "direct", "chains": 2, "lines": 16, "pattern": "diagonal"},
              live="29 15 1")

    # Experimental timings are generated without enforcing protocol ordering.
    for overrides in [
        dict(en_start=0, gray_start=0, row_start=0, frame_tail=0),
        dict(en_start=65536, gray_start=0),
    ]:
        check(current | {"timing": reference | overrides})

    # ICND data/ROW regression when timing is omitted. RT controls intentionally
    # differ: idle and all non-display portions are now continuously blanked.
    # Repeat latch intentionally differs from HEAD: it now clocks 16 gray bits.
    baseline = temp / "baseline.rs"
    baseline.write_text(run(["git", "show", "HEAD:icnd2069/rp2350/src/protocol.rs"], cwd=ROOT))
    template = '''#![allow(dead_code)]
#[path = {source}] mod protocol;
use protocol::*;
use std::io::Write;
fn main() {{
    // Uniform gray isolates waveform timing from gradient changes since HEAD.
    let image = pattern_frame_range(Pattern::DiagonalReverse, [255, 255]);
    let mut config = vec![0; FRAME_WORDS + CFG_POST_CLR_DCLKS];
    let mut normal = vec![0; NORMAL_FRAME_DCLKS];
    prepare_frames(&mut config, &mut normal, &image);
    let mut stdout = std::io::stdout().lock();
    for word in config.iter().chain(normal.iter()) {{
        stdout.write_all(&word.to_le_bytes()).unwrap();
    }}
}}
'''
    for board in ("hdl", "dev", "direct"):
        legacy = {k: v for k, v in unshifted.items() if k not in ("timing", "regs", "regs_high_level", "repeat_latch")}
        legacy.update(lines=54, scan_repeats=1)
        env = build_env(legacy | {"board": board, "pattern": "diagonal_rev"})
        # Older protocol.rs parses this env var as a number even without timing.
        env.pop("ICND2069_TIMING_EN_START", None)
        outputs = []
        for source in (baseline, ROOT / "src/protocol.rs"):
            code = template.format(source=json.dumps(str(source)))
            run(["rustc", "--edition=2021", "--crate-name", "dump", "-O", "-", "-o", binary],
                input=code, env=env)
            outputs.append(subprocess.check_output([binary]))
        mask = ~((1 << 16) | ((1 << 15) | (1 << 17) if board == "direct"
                            else (1 << 18) | (1 << 20)))
        pins = [[word[0] & mask for word in struct.iter_unpack("<I", output)] for output in outputs]
        assert pins[0] == pins[1], board
        print(f"PASS {board}: timing omitted, {len(outputs[0])} DMA bytes retain ICND signals from HEAD", flush=True)
