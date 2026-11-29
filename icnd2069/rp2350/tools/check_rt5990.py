#!/usr/bin/env python3
"""Check RT5990 runtime timing on host; never accesses SWD or changes config.json."""
import json
from pathlib import Path
import subprocess
import tempfile
from config_env import ROOT, build_env

config = json.loads((ROOT / "config.json").read_text())
with tempfile.TemporaryDirectory(prefix="icnd2069-rt-") as directory:
    binary = str(Path(directory) / "check")
    variants = []
    for board in ("direct", "hdl", "dev"):
        for groups in (1, 8, 64):
            settings = config | {"board": board, "chains": 2, "line_shit": 0,
                                 "rt5990_shift": 0, "rt5990_bk_high": 8}
            settings.pop("line_rshift", None)
            settings.pop("line_rshit", None)
            settings["regs_high_level"] = settings["regs_high_level"] | {"scan_repeats": groups}
            variants.append(settings)
    legacy = {k: v for k, v in config.items() if k not in ("regs", "regs_high_level", "timing")}
    legacy |= {"lines": 54, "scan_repeats": 1}
    variants += [legacy, legacy | {"keep_scan_time": True},
                 legacy | {"keep_scan_time": True, "timing": config["timing"]},
                 config | {"regs_high_level": config["regs_high_level"] | {"lines": 1}}]
    for settings in variants:
        env = build_env(settings) | {"ICND2069_TEST_LIVE_LAYOUT": "1"}
        subprocess.run(["rustc", "--edition=2021", "-O", str(ROOT / "tools/check_rt5990.rs"),
                        "-o", binary], env=env, check=True)
        subprocess.run([binary], env=env, check=True)
    # Exercise the actual updater and fixed-config comparison, without SWD.
    for overrides in [
        {"disable_rt5990": True}, {"disable_rt5990": False},
        {"rt5990_bk_high": 1}, {"rt5990_bk_high": 81},
        {"rt5990_shift": -80}, {"rt5990_shift": 80},
        {"line_shit": -53, "rt5990_shift": -80},
        {"line_shit": 53, "rt5990_shift": 80, "disable_rt5990": True},
    ]:
        path = Path(directory) / "config.json"
        path.write_text(json.dumps(config | overrides))
        subprocess.run(["python3", "tools/update_live.py", "--check", "--config", str(path)],
                       cwd=ROOT, check=True)
    for overrides in [{"rt5990_bk_high": 0}, {"rt5990_bk_high": 82},
                      {"rt5990_shift": -81}, {"rt5990_shift": 81}]:
        try:
            build_env(config | overrides)
        except RuntimeError as error:
            assert next(iter(overrides)) in str(error), error
        else:
            raise AssertionError(f"invalid setting accepted: {overrides}")
    print("PASS update.sh --check: disable toggles, width/phase endpoints; invalid values rejected")
