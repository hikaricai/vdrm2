#!/usr/bin/env python3
"""Apply picture settings, chip registers and RT5990 row delay over SWD."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile
import time


def run(*args, env=None):
    result = subprocess.run(args, capture_output=True, text=True, env=env, timeout=10)
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or result.stdout.strip())
    return result.stdout


def latest(directory, glob):
    return max(directory.glob(glob), key=lambda p: p.stat().st_mtime_ns, default=None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("config.json"), help="JSON file to apply")
    parser.add_argument("--check", action="store_true", help="validate config without accessing SWD")
    parser.add_argument("--speed", type=int, help="SWD speed in kHz")
    parser.add_argument("--probe", help="probe-rs probe selector")
    args = parser.parse_args()
    target = Path("target")
    release = target / "thumbv8m.main-none-eabihf/release"
    elf = release / "icnd2069-demo"
    builder = latest(target / "release/build", "icnd2069-demo-*/build-script-build")
    baked = latest(release / "build", "icnd2069-demo-*/out/live_config.json")
    if not (elf.is_file() and builder and baked):
        raise RuntimeError("先用 cargo run --release 烧录一次支持热更新的固件。")

    with tempfile.TemporaryDirectory(prefix="icnd2069-live-") as tmp:
        tmp = Path(tmp)
        shutil.copyfile(args.config, tmp / "config.json")
        run(str(builder.resolve()), env=os.environ | {
            "CARGO_MANIFEST_DIR": str(tmp), "OUT_DIR": str(tmp),
        })
        requested = json.loads((tmp / "live_config.json").read_text())
        original = json.loads(baked.read_text())
        if requested.get("abi") != 4 or original.get("abi") != 4 or len(requested["words"]) != 51:
            raise RuntimeError("请先构建并烧录支持正负行移位热更新的新版固件。")
        fixed, old = requested["fixed"], original["fixed"]
        differences = sorted(k for k in fixed.keys() | old.keys()
                             if (k in fixed) != (k in old) or fixed.get(k) != old.get(k))
        if differences:
            raise RuntimeError("以下配置需要重新编译烧录：" + ", ".join(differences))
        if args.check:
            print("config.json 校验通过；没有访问 SWD。")
            return

        address = next((int(parts[0], 16) for line in run("nm", "-g", str(elf)).splitlines()
                        if len(parts := line.split()) == 3 and parts[-1] == "ICND2069_LIVE"), None)
        published = 4 + len(requested["words"])
        word_count = published + 3
        if address is None or address % 4 or not 0x20000000 <= address <= 0x20080000 - 4 * word_count:
            raise RuntimeError("本地 ELF 没有有效的 RAM 更新入口；请烧录支持热更新的固件。")
        swd = ["--chip", "RP235x", "--protocol", "swd", "--non-interactive"]
        if args.speed is not None:
            swd += ["--speed", str(args.speed)]
        if args.probe:
            swd += ["--probe", args.probe]

        def read(at, count):
            path = tmp / "read.bin"
            run("probe-rs", "read", *swd, "--output", str(path), "--format", "binary",
                "b32", hex(at), str(count))
            return struct.unpack(f"<{count}I", path.read_bytes())

        with (target / ".icnd2069-live.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            state = read(address, word_count)
            if list(state[:3]) != [0x49434E04, *requested["id"]]:
                raise RuntimeError("板上固件与本地构建不匹配，或没有运行；请先烧录支持热更新的固件。")
            if state[3] != state[published]:
                raise RuntimeError("上一次更新尚未完成；请确认固件仍在运行。")
            seq = state[published] % 0xFFFFFFFF + 1
            run("probe-rs", "write", *swd, "b32", hex(address + 16),
                *map(hex, [*requested["words"], seq]))
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                if read(address + 12, 1)[0] == seq:
                    rows, clocks = read(address + 4 * (published + 1), 2)
                    if rows != requested["words"][-1]:
                        raise RuntimeError(f"行延迟回读不一致：请求 {requested['words'][-1]}，实际 {rows}")
                    rows, clocks = (v if v < 0x80000000 else v - 0x100000000
                                    for v in (rows, clocks))
                    direction = "提前" if clocks < 0 else "延后"
                    print(f"配置已更新；line_shit={rows}，RT5990 相对 ICND ROW {direction} {abs(clocks)} DCLK；未写 Flash。")
                    return
                time.sleep(0.05)
            raise RuntimeError("固件未确认更新；请确认目标未暂停。")


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError, ValueError, struct.error, subprocess.TimeoutExpired) as error:
        raise SystemExit(str(error)) from None
