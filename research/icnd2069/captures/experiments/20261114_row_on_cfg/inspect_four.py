"""Identify live four-channel signals and measure configuration overlap."""
import bisect
import collections
import configparser
import json
from pathlib import Path
import sys
import zipfile

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "rp2350/tools"))
from analyze_capture import edges, bit

path = Path(sys.argv[1])
with zipfile.ZipFile(path) as z:
    cfg = configparser.ConfigParser()
    cfg.read_string(z.read("header").decode())
    h = cfg["header"]
    n, blocks = int(h["total samples"]), int(h["total blocks"])
    number, unit = h["samplerate"].split()
    rate = float(number) * {"MHz": 1e6, "GHz": 1e9, "kHz": 1e3, "Hz": 1}[unit]
    planes = [b"".join(z.read(f"L-{ch}/{b}") for b in range(blocks)) for ch in range(4)]
ee = [edges(p, n) for p in planes]
clk = ee[0][0]
le_commands = []
for start in ee[1][0]:
    j = bisect.bisect_right(ee[1][1], start)
    if j < len(ee[1][1]):
        end = ee[1][1][j]
        first,last = bisect.bisect_left(clk,start),bisect.bisect_left(clk,end)
        le_commands.append((start,end,last-first,last))
syncs = [c[1] for c in le_commands if c[2] == 3]
result = {"capture": path.name, "duration_ms": n * 1000 / rate, "channels": {}}
for ch, (up, down) in enumerate(ee):
    widths, commands = [], []
    for start in up:
        j = bisect.bisect_right(down, start)
        if j == len(down):
            continue
        end = down[j]
        widths.append(end - start)
        count = bisect.bisect_left(clk, end) - bisect.bisect_left(clk, start)
        commands.append((start, end, count))
    result["channels"][ch] = {
        "rises": len(up),
        "high_width_samples_top": collections.Counter(widths).most_common(12),
        "DCLK_counts_while_high": collections.Counter(c[2] for c in commands).most_common(20),
        "rise_period_samples_top": collections.Counter(b-a for a,b in zip(up,up[1:])).most_common(8),
    }
    if ch != 0:
        result["channels"][ch]["long_pulses_us"] = [
            [round(a * 1e6 / rate, 3), round((b-a)*1e6/rate,3), c]
            for a,b,c in commands if b-a > 2000][:30]
# Configuration is identified independently by the 1 MHz DCLK train.
slow = [(a,b) for a,b in zip(clk,clk[1:]) if 0.9e-6 * rate < b-a < 1.1e-6 * rate]
ranges = []
for a,b in slow:
    if ranges and a == ranges[-1][1]:
        ranges[-1][1] = b
    else:
        ranges.append([a,b])
result["slow_clock_segments"] = []
for start,end in ranges:
    if end-start < 100e-6 * rate:
        continue
    item = {"start_us": start*1e6/rate, "end_us":end*1e6/rate}
    for ch in range(1,4):
        up,down = ee[ch]
        item[f"ch{ch}_rises"] = bisect.bisect_left(up,end)-bisect.bisect_left(up,start)
        item[f"ch{ch}_initial"] = bit(planes[ch],start)
        item[f"ch{ch}_falls"] = bisect.bisect_left(down,end)-bisect.bisect_left(down,start)
    cfg = [c for c in le_commands if start <= c[0] < end]
    item["command_counts"] = dict(collections.Counter(c[2] for c in cfg))
    writes = []
    margins = []
    for a,b,count,last in cfg:
        if count == 5 and last >= 32:
            values = []
            for begin in (last-32,last-16):
                value = 0
                for t in clk[begin:begin+16]:
                    value = (value << 1) | bit(planes[3],t)
                values.append(value)
            writes.append(values)
        for t in (a,b):
            i = bisect.bisect_right(clk,t)
            if 0 < i < len(clk):
                margins.append((clk[i]-t)*1e9/rate)
    item["LE_setup_before_DCLK_rise_ns_min_max"] = [min(margins),max(margins)]
    item["register_words"] = [f"{pair[-1]:04x}" for pair in writes]
    item["cascade_copy_mismatches"] = sum(a!=b for a,b in writes)
    prefix = clk[max(0,bisect.bisect_left(clk,start)-34)]
    following = next((t for t in syncs if t > end),n)
    item["ROW_rises_prefix_through_next_VSYNC"] = (
        bisect.bisect_left(ee[2][0],following)-bisect.bisect_left(ee[2][0],prefix))
    item["VSYNC_in_configuration_prefix"] = sum(prefix <= t < start for t in syncs)
    result["slow_clock_segments"].append(item)
cfg_falls = [c[1] for c in le_commands if c[2] == 5]
normal = [(a,b) for a,b in zip(syncs,syncs[1:])
          if bisect.bisect_left(cfg_falls,b) == bisect.bisect_left(cfg_falls,a)]
result["normal_frames"] = {
    "count":len(normal),
    "period_us_min_max": [min((b-a)*1e6/rate for a,b in normal),
                         max((b-a)*1e6/rate for a,b in normal)] if normal else [],
    "ROW_counts": dict(collections.Counter(
        bisect.bisect_left(ee[2][0],b)-bisect.bisect_left(ee[2][0],a) for a,b in normal)),
}
fast_blocks = []
begin = None
for i,(a,b) in enumerate(zip(clk,clk[1:])):
    fast = 10e-9 * rate < b-a < 50e-9 * rate
    if fast and begin is None:
        begin = i
    elif not fast and begin is not None:
        if begin > 0:
            fast_blocks.append((begin,i))
        begin = None
result["complete_fast_block_clock_counts"] = dict(collections.Counter(
    end-begin+1 for begin,end in fast_blocks))
result["normal_block_idle_us_min_max"] = []
idle = [(clk[fast_blocks[i+1][0]]-clk[end])/rate*1e6
        for i,(begin,end) in enumerate(fast_blocks[:-1])
        if fast_blocks[i+1][0] == end+1]
if idle:
    result["normal_block_idle_us_min_max"] = [min(idle),max(idle)]
if len(sys.argv) > 2:
    Path(sys.argv[2]).write_text(json.dumps(result,indent=2)+"\n")
print(json.dumps(result, indent=2))
