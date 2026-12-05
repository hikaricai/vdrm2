"""Verify physical slow-clear -> fast-clear -> full grayscale -> VSYNC order."""
import bisect
import collections
import configparser
import json
from pathlib import Path
import sys
import zipfile

root = Path(__file__).resolve().parent
sys.path.insert(0, str(root.parents[2] / "rp2350/tools"))
from analyze_capture import bit, edges

settings = json.loads((root / "config.json").read_text())
continuous = "--continuous" in sys.argv
with zipfile.ZipFile(root / ("continuous.dsl" if continuous else "after.dsl")) as capture:
    header = configparser.ConfigParser()
    header.read_string(capture.read("header").decode())
    h = header["header"]
    count, blocks = int(h["total samples"]), int(h["total blocks"])
    number, unit = h["samplerate"].split()
    rate = float(number) * {"MHz": 1e6, "GHz": 1e9, "kHz": 1e3, "Hz": 1}[unit]
    planes = [b"".join(capture.read(f"L-{ch}/{b}") for b in range(blocks))
              for ch in range(4)]

signals = [edges(plane, count) for plane in planes]
clk = signals[0][0]
commands = []
for start in signals[1][0]:
    j = bisect.bisect_right(signals[1][1], start)
    if j < len(signals[1][1]):
        end = signals[1][1][j]
        commands.append((start, end,
                         bisect.bisect_left(clk, end) - bisect.bisect_left(clk, start)))

def clock_blocks(hz):
    period = rate / hz
    result = []
    begin = None
    for i in range(len(clk) - 1):
        match = abs(clk[i + 1] - clk[i] - period) <= 2
        if match and begin is None:
            begin = i
        elif not match and begin is not None:
            result.append((begin, i))
            begin = None
    if begin is not None:
        result.append((begin, len(clk) - 1))
    return result

def in_block(command, block):
    return clk[block[0]] <= command[0] <= clk[block[1]]

def check_clear(first, last):
    assert all(bit(planes[ch], t) == 0
               for t in clk[first:last + 1] for ch in (1, 2, 3)), \
        "LE, ROW and SIN must remain low throughout clearing"

fast = clock_blocks(settings["dclk_mhz"] * 1e6)
slow = clock_blocks(settings["cfg_dclk_mhz"] * 1e6)
required = 16 * max(settings["chains"], settings["cfg_chains"])
results = []
for block in slow:
    cfg = [command for command in commands if in_block(command, block)]
    writes = [command for command in cfg if command[2] == 5]
    if not writes:
        continue
    assert len(writes) == 49
    assert not any(command[2] == 3 for command in cfg)
    assert all(bit(planes[2], t) == 0 for t in clk[block[0]:block[1] + 1])
    clear_start = bisect.bisect_left(clk, writes[-1][1])
    slow_zeros = block[1] - clear_start + 1
    assert slow_zeros >= required
    check_clear(clear_start, block[1])
    following = [candidate for candidate in fast if candidate[0] > block[1]]
    if continuous:
        grayscale = following[0]
        clear = (grayscale[0], grayscale[0] + required - 1)
    else:
        clear, grayscale = following[:2]
    fast_zeros = clear[1] - clear[0] + 1
    assert fast_zeros == required
    check_clear(*clear)
    gray_commands = [command for command in commands if in_block(command, grayscale)]
    assert collections.Counter(command[2] for command in gray_commands) == {
        1: settings["lines"] * 16
    }, "a complete grayscale frame must precede VSYNC"
    assert all(bit(planes[2], t) == 0
               for t in clk[clear[0]:grayscale[1] + 1])
    sync = next(command for command in commands
                if command[0] > clk[grayscale[1]] and command[2] == 3)
    results.append({
        "WR_CFG": len(writes),
        "slow_zero_clocks_including_boundary_padding": slow_zeros,
        "fast_zero_clocks": fast_zeros,
        "grayscale_block_clocks": grayscale[1] - grayscale[0] + 1,
        "fast_clear_and_grayscale_share_continuous_block": continuous,
        "fast_DCLK_period_ns_min_max": [
            min(clk[i + 1] - clk[i] for i in range(grayscale[0], grayscale[1])) * 1e9 / rate,
            max(clk[i + 1] - clk[i] for i in range(grayscale[0], grayscale[1])) * 1e9 / rate,
        ],
        "DATA_LATCH_before_VSYNC": len(gray_commands),
        "VSYNC_after_grayscale_us": (sync[0] - clk[grayscale[1]]) * 1e6 / rate,
        "ROW_during_configuration_clear_and_grayscale": 0,
    })
assert results, "capture must contain at least one complete configuration"
print(json.dumps({"capture_ms": count * 1e3 / rate, "configurations": results}, indent=2))
