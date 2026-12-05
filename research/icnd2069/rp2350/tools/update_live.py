#!/usr/bin/env python3
"""Apply picture settings, chip registers and RT5990 row delay over SWD."""
import argparse
import fcntl
import json
import os
from pathlib import Path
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
    parser.add_argument("--config", type=Path, default=Path("config.py"), help="Python config or archived JSON")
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
        output = run(str(builder.resolve()), env=os.environ | {
            "ICND2069_CONFIG_PATH": str(args.config.resolve()), "OUT_DIR": str(tmp),
        })
        for line in output.splitlines():
            if line.startswith("cargo:warning=[行时序]"):
                print(line.removeprefix("cargo:warning="), flush=True)
        requested = json.loads((tmp / "live_config.json").read_text())
        original = json.loads(baked.read_text())
        if requested.get("abi") != 5 or original.get("abi") != 5 or len(requested["words"]) != 54:
            raise RuntimeError("请先构建并烧录支持 RT5990 开关、BK 宽度和细移位热更新的新版固件。")
        fixed, old = requested["fixed"], original["fixed"]
        differences = sorted(k for k in fixed.keys() | old.keys()
                             if (k in fixed) != (k in old) or fixed.get(k) != old.get(k))
        if differences:
            raise RuntimeError("以下配置需要重新编译烧录：" + ", ".join(differences))
        if args.check:
            print(f"{args.config.name} 校验通过；没有访问 SWD。")
            return

        address = next((int(parts[0], 16) for line in run("nm", "-g", str(elf)).splitlines()
                        if len(parts := line.split()) == 3 and parts[-1] == "ICND2069_LIVE"), None)
        published = 4 + len(requested["words"])
        word_count = published + 6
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
            if list(state[:3]) != [0x49434E05, *requested["id"]]:
                raise RuntimeError("板上固件与本地构建不匹配，或没有运行；请先烧录支持热更新的固件。")
            if state[3] != state[published]:
                raise RuntimeError("上一次更新尚未完成；请确认固件仍在运行。")
            seq = state[published] % 0xFFFFFFFF + 1
            run("probe-rs", "write", *swd, "b32", hex(address + 16),
                *map(hex, [*requested["words"], seq]))
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                if read(address + 12, 1)[0] == seq:
                    rows, clocks, disabled, width, fine = read(address + 4 * (published + 1), 5)
                    if [rows, disabled, width, fine] != requested["words"][-4:]:
                        raise RuntimeError("RT5990 参数回读与请求不一致。")
                    rows, clocks = (v if v < 0x80000000 else v - 0x100000000
                                    for v in (rows, clocks))
                    fine = fine if fine < 0x80000000 else fine - 0x100000000
                    direction = "提前" if clocks < 0 else "延后"
                    status = "已关闭，BK持续消隐" if disabled else f"相对 ICND ROW {direction} {abs(clocks)} DCLK"
                    print(f"配置已更新；line_shit={rows}，rt5990_shift={fine}，BK高电平={width} DCLK；RT5990 {status}；未写 Flash。")
                    return
                time.sleep(0.05)
            raise RuntimeError("固件未确认更新；请确认目标未暂停。")


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError, ValueError, struct.error, subprocess.TimeoutExpired) as error:
        raise SystemExit(str(error)) from None
