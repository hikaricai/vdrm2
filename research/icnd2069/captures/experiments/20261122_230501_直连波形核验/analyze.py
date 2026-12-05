"""Analyze the original DSL against reference words generated from active firmware."""
import argparse
import collections
import configparser
import csv
import hashlib
import json
from pathlib import Path
import zipfile

import numpy as np


def hist(values):
    keys, counts = np.unique(values, return_counts=True)
    return {str(int(k)): int(v) for k, v in zip(keys, counts)}


def edges(values):
    return (np.flatnonzero(values[1:] > values[:-1]) + 1,
            np.flatnonzero(values[1:] < values[:-1]) + 1)


def commands(lat, clocks):
    up, down = edges(lat)
    ends = np.searchsorted(down, up, side="right")
    valid = ends < len(down)
    starts = np.searchsorted(clocks, up[valid])
    stops = np.searchsorted(clocks, down[ends[valid]])
    return starts, stops - starts


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("capture", type=Path)
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    with zipfile.ZipFile(args.capture) as archive:
        cfg = configparser.ConfigParser()
        cfg.read_string(archive.read("header").decode())
        header = dict(cfg["header"])
        n = int(header["total samples"])
        planes = [np.unpackbits(np.frombuffer(archive.read(f"L-{ch}/0"),
                                             dtype=np.uint8),
                                bitorder="little")[:n] for ch in range(4)]
    assert header["samplerate"] == "250 MHz", header["samplerate"]
    sample_ns = 4
    clk, clk_down = edges(planes[1])
    starts, widths = commands(planes[2], clk)
    syncs = starts[widths == 3]
    sampled_lat = planes[2][clk]
    sampled_data = planes[3][clk]
    reference = np.fromfile(here / "reference-normal.bin", dtype="<u4")
    image = np.fromfile(here / "reference-image.bin", dtype="<u2").reshape(54, 30)
    expected_lat = ((reference & 0x7000) != 0).astype(np.uint8)
    expected_data = ((reference & 0x777) != 0).astype(np.uint8)
    ref_starts, ref_widths = commands(expected_lat, np.arange(len(reference)))
    ref_sync = int(ref_starts[ref_widths == 3][0])
    frame_results = []
    rows = []
    for frame, (left, right) in enumerate(zip(syncs, syncs[1:])):
        base = int(left) - ref_sync
        actual_lat = sampled_lat[base:base + len(reference)]
        actual_data = sampled_data[base:base + len(reference)]
        latch_ids = starts[(starts > left) & (starts < right) & (widths == 1)]
        tail_start = base + len(reference)
        tail_end = int(right) - ref_sync
        result = {
            "frame": frame,
            "vsync_time_us": float(clk[left] * sample_ns / 1000),
            "period_clocks": int(right - left),
            "latches": len(latch_ids),
            "lat_bit_mismatches": int(np.count_nonzero(actual_lat != expected_lat)),
            "data_bit_mismatches": int(np.count_nonzero(actual_data != expected_data)),
            "idle_clocks": tail_end - tail_start,
            "idle_nonzero_bits": int(np.count_nonzero(sampled_lat[tail_start:tail_end])
                                     + np.count_nonzero(sampled_data[tail_start:tail_end])),
            "pixel_word_mismatches": 0,
        }
        if len(latch_ids) != 864:
            frame_results.append(result)
            continue
        for row in range(54):
            ids = latch_ids[row * 16:(row + 1) * 16]
            words = []
            for index, latch in enumerate(ids):
                bits = sampled_data[latch - 31:latch + 1]
                far = sum(int(b) << (15 - i) for i, b in enumerate(bits[:16]))
                near = sum(int(b) << (15 - i) for i, b in enumerate(bits[16:]))
                out = 15 - index
                expected = [int(image[row, chip * 15 + out]) if out < 15 else 0
                            for chip in range(2)]
                result["pixel_word_mismatches"] += int(near != expected[0]) + int(far != expected[1])
                words.append([near, far])
            if frame == 0:
                target = row % 30
                rows.append({
                    "row": row, "chip": target // 15, "out": target % 15,
                    "gray": int(image[row, target]), "latches": len(ids),
                    "first_latch_us": float(clk[ids[0]] * sample_ns / 1000),
                    "latch_intervals_clocks": np.diff(ids).tolist(),
                    "words_out15_to_out0_near_far": words,
                })
        frame_results.append(result)
    timing = {}
    for name, channel in [("DATA", 3), ("LAT", 2)]:
        up, down = edges(planes[channel])
        changes = np.sort(np.concatenate([up, down]))
        # Every observed transition must lie between consecutive CLK rises.
        previous = np.searchsorted(clk, changes, side="right") - 1
        following = previous + 1
        valid = (previous >= 0) & (following < len(clk))
        hold = (changes[valid] - clk[previous[valid]]) * sample_ns
        setup = (clk[following[valid]] - changes[valid]) * sample_ns
        changes = changes[(changes >= clk_down[0]) & (changes <= clk_down[-1])]
        fall_ids = np.searchsorted(clk_down, changes)
        fall_ids = np.clip(fall_ids, 0, len(clk_down) - 1)
        fall_prev = np.maximum(fall_ids - 1, 0)
        nearest = np.where(np.abs(changes - clk_down[fall_prev]) <=
                           np.abs(changes - clk_down[fall_ids]), fall_prev, fall_ids)
        timing[name] = {"setup_ns_histogram": hist(setup),
                        "hold_ns_histogram": hist(hold),
                        "transition_minus_nearest_clk_fall_ns": hist(
                            (changes - clk_down[nearest]) * sample_ns)}
    high_ends = np.searchsorted(clk_down, clk, side="right")
    good = high_ends < len(clk_down)
    report = {
        "capture": str(args.capture.resolve()),
        "capture_sha256": hashlib.sha256(args.capture.read_bytes()).hexdigest(),
        "header": header,
        "mapping_inferred_from_edges_and_reference": {
            "CH0": "constant", "CH1": "DCLK", "CH2": "LE/LAT", "CH3": "SIN/DATA"},
        "duration_ms": n * sample_ns / 1e6,
        "reference_words": len(reference), "reference_vsync_word": ref_sync,
        "complete_frames": len(frame_results),
        "commands": hist(widths), "vsync_count": len(syncs),
        "clock": {"rises": len(clk),
                  "period_ns_histogram": hist(np.diff(clk) * sample_ns),
                  "high_ns_histogram": hist((clk_down[high_ends[good]] - clk[good]) * sample_ns)},
        "timing": timing, "frames": frame_results, "first_complete_frame_rows": rows,
    }
    (here / "analysis.json").write_text(json.dumps(report, indent=2) + "\n")
    with (here / "rows.csv").open("w") as stream:
        writer = csv.writer(stream)
        writer.writerow(["row", "chip", "out", "gray", "latches", "first_latch_us",
                         "latch_intervals_clocks"])
        for row in rows:
            writer.writerow([row[k] for k in ["row", "chip", "out", "gray", "latches",
                                              "first_latch_us", "latch_intervals_clocks"]])
    # Plot actual samples from the first complete row; labels are decoded events.
    left_sample, right_sample = 6250, 7825  # 25.000 .. 31.300 us
    plot_width, x0 = 1000, 100
    def xpos(sample):
        return x0 + (int(sample) - left_sample) * plot_width / (right_sample - left_sample)
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1160" height="330" viewBox="0 0 1160 330">',
           '<rect width="1160" height="330" fill="white"/>',
           '<g font-family="Arial,sans-serif" font-size="13" fill="#172b4d">',
           '<text x="30" y="25">Actual capture: row 0 — 15 zero latches + 1 gray latch = 16</text>']
    for us in np.arange(25, 31.1, 1):
        x = xpos(us * 250)
        svg.append(f'<path d="M{x:.2f} 48V280" stroke="#e5e7eb"/>'
                   f'<text x="{x:.2f}" y="310" text-anchor="middle">{us:.0f} us</text>')
    for label, channel, baseline, color in [
            ("CLK", 1, 105, "#64748b"), ("LAT", 2, 185, "#2563eb"),
            ("DATA", 3, 265, "#059669")]:
        data = planes[channel][left_sample:right_sample + 1]
        change = np.flatnonzero(data[1:] != data[:-1]) + 1
        path = [f"M{xpos(left_sample):.2f},{baseline - int(data[0]) * 32}"]
        for offset in change:
            path.append(f"H{xpos(left_sample + offset):.2f}V{baseline - int(data[offset]) * 32}")
        path.append(f"H{xpos(right_sample):.2f}")
        svg.append(f'<text x="25" y="{baseline - 10}">{label}</text>'
                   f'<path d="{" ".join(path)}" fill="none" stroke="{color}" stroke-width="1.3"/>')
    first_ids = starts[(starts > syncs[0]) & (starts < syncs[1]) & (widths == 1)][:16]
    for i, latch in enumerate(first_ids):
        svg.append(f'<text x="{xpos(clk[latch]):.2f}" y="140" text-anchor="middle">{i+1}</text>')
    svg.extend(['<text x="105" y="58">OUT15 ... OUT1: all zero</text>',
                f'<text x="{xpos(clk[first_ids[-1]]) - 45:.2f}" y="58">OUT0 = 255</text>',
                '<text x="775" y="230">Clear shift registers; LAT stays low</text>',
                '</g></svg>'])
    (here / "first-row.svg").write_text("\n".join(svg) + "\n")
    summary = {k: v for k, v in report.items()
               if k not in ("header", "frames", "first_complete_frame_rows")}
    summary["frame_statistics"] = {
        key: dict(collections.Counter(frame[key] for frame in frame_results))
        for key in ["period_clocks", "latches", "lat_bit_mismatches", "data_bit_mismatches",
                    "pixel_word_mismatches", "idle_clocks", "idle_nonzero_bits"]}
    summary["sample_rows"] = [rows[i] for i in [0, 1, 14, 15, 29, 30]]
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
