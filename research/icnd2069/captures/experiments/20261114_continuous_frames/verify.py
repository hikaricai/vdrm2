"""Check DCLK continuity across normal frame boundaries and protocol counts."""
import bisect
import collections
import configparser
import json
import math
from pathlib import Path
import sys
import zipfile

root = Path(__file__).resolve().parent
sys.path.insert(0, str(root.parents[2] / "rp2350/tools"))
from analyze_capture import bit, edges

settings = json.loads((root / "config.json").read_text())
with zipfile.ZipFile(root / (sys.argv[1] if len(sys.argv) > 1 else "after.dsl")) as capture:
    header = configparser.ConfigParser()
    header.read_string(capture.read("header").decode())
    h = header["header"]
    count, blocks = int(h["total samples"]), int(h["total blocks"])
    number, unit = h["samplerate"].split()
    rate = float(number) * {"MHz": 1e6, "GHz": 1e9, "kHz": 1e3, "Hz": 1}[unit]
    planes = [b"".join(capture.read(f"L-{ch}/{block}") for block in range(blocks))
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
assert all(command[2] in (1, 3, 5, 11, 14) for command in commands)
ends = [command[1] for command in commands]
syncs = [command[1] for command in commands if command[2] == 3]
expected = rate / (settings["dclk_mhz"] * 1e6)
frames = []
periods = collections.Counter()
tail_periods = collections.Counter()
for start, end in zip(syncs, syncs[1:]):
    frame_commands = commands[bisect.bisect_left(ends, start)
                              :bisect.bisect_left(ends, end)]
    if any(command[2] == 5 for command in frame_commands):
        continue
    data = [command for command in frame_commands if command[2] == 1]
    assert len(data) == settings["lines"] * 16
    rows = bisect.bisect_left(signals[2][0], end) - bisect.bisect_left(signals[2][0], start)
    assert rows == settings["lines"] * settings["scan_repeats"]
    first, last = bisect.bisect_left(clk, start), bisect.bisect_left(clk, end)
    for i in range(first, last - 1):
        delta = clk[i + 1] - clk[i]
        assert math.floor(expected) - 1 <= delta <= math.ceil(expected) + 1, \
            f"DCLK discontinuity inside normal frame: {delta * 1e9 / rate} ns"
        periods[delta] += 1
    # Includes the old frame's tail, software interval, next prefix and VSYNC.
    tail_first = bisect.bisect_left(clk, data[-1][1])
    for i in range(tail_first, last - 1):
        tail_periods[clk[i + 1] - clk[i]] += 1
    frames.append((end - start) * 1e6 / rate)
assert frames and tail_periods, "need complete normal frames and their boundaries"
configurations = []
writes = [command for command in commands if command[2] == 5]
for group in range(0, len(writes), 49):
    batch = writes[group:group + 49]
    assert len(batch) == 49
    values = []
    for command in batch:
        end = bisect.bisect_left(clk, command[1])
        copies = []
        for copy in range(settings["cfg_chains"]):
            value = 0
            for t in clk[end - 16 * (copy + 1):end - 16 * copy]:
                value = (value << 1) | bit(planes[3], t)
            copies.append(value)
        assert len(set(copies)) == 1, "configuration copies must remain intact"
        values.append(copies[0])
    assert values[:2] == [0x00aa, 0x01aa]
    assert values[-2:] == [0x0055, 0x0155]
    first = bisect.bisect_left(clk, batch[0][0])
    last = bisect.bisect_left(clk, batch[-1][1])
    slow_periods = [clk[i + 1] - clk[i] for i in range(first, last - 1)]
    expected_slow = rate / (settings["cfg_dclk_mhz"] * 1e6)
    assert all(abs(period - expected_slow) <= 1 for period in slow_periods)
    configurations.append({
        "WR_CFG": 49,
        "unlock_and_lock_correct": True,
        "cascade_copies_identical": True,
        "configuration_DCLK_period_ns_min_max": [
            min(slow_periods) * 1e9 / rate, max(slow_periods) * 1e9 / rate
        ],
    })
print(json.dumps({
    "duration_ms": count * 1e3 / rate,
    "normal_frames_checked": len(frames),
    "DATA_LATCH_per_frame": settings["lines"] * 16,
    "ROW_per_frame": settings["lines"] * settings["scan_repeats"],
    "DCLK_period_ns_counts": {str(k * 1e9 / rate): v for k, v in sorted(periods.items())},
    "frame_tail_through_next_VSYNC_DCLK_period_ns_counts": {
        str(k * 1e9 / rate): v for k, v in sorted(tail_periods.items())
    },
    "normal_frame_period_us_min_max": [min(frames), max(frames)],
    "configuration_WR_CFG_count": sum(command[2] == 5 for command in commands),
    "configuration_checks": configurations,
}, indent=2))
