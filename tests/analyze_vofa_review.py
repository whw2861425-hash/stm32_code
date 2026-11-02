"""Analyze a VOFA CSV exported through its UI; never controls the MCU."""
import csv
import hashlib
import json
import math
from pathlib import Path
from statistics import mean, median, pstdev
import sys

source = Path(sys.argv[1])
with source.open(encoding="utf-8-sig", newline="") as stream:
    reader = csv.reader(stream)
    header = next(reader)
    rows = [[float(v) for v in row] for row in reader if row]
if len(header) != 32 or not rows or any(len(r) != 32 for r in rows):
    raise ValueError("Expected 32-channel nonempty CSV")
if any(not math.isfinite(v) for r in rows for v in r):
    raise ValueError("Non-finite sample")

def extent(values):
    return {"mean": mean(values), "min": min(values), "max": max(values),
            "std": pstdev(values)}

breaks = [{"row": i + 1, "from": rows[i - 1][0], "to": rows[i][0],
           "dt": rows[i][0] - rows[i - 1][0]}
          for i in range(1, len(rows))
          if not 0 < rows[i][0] - rows[i - 1][0] <= .031]
normal_dt = [rows[i][0] - rows[i - 1][0] for i in range(1, len(rows))
             if 0 < rows[i][0] - rows[i - 1][0] <= .031]
runs = []
for channel in range(4):
    b = 1 + 6 * channel
    active = []
    for index, row in enumerate(rows):
        discontinuous = index > 0 and not 0 < row[0] - rows[index - 1][0] <= .031
        if active and (row[b] != active[-1][1][b] or discontinuous):
            runs.append((channel, active))
            active = []
        if row[b] != 0:
            active.append((index, row))
    if active:
        runs.append((channel, active))

result = {"source": str(source.resolve()), "sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
          "rows": len(rows), "time_start": rows[0][0], "time_end": rows[-1][0],
          "median_sample_dt": median(normal_dt) if normal_dt else None,
          "breaks": breaks, "units": "unspecified; verify from targets and firmware",
          "fault_values": sorted(set(r[25] for r in rows)),
          "fault_rows": sum(r[25] != 0 for r in rows),
          "voltage": extent([r[28] for r in rows]),
          "voltage_invalid_rows": sum(r[29] != 1 for r in rows),
          "last_frame": rows[-1], "runs": []}
for channel, indexed in runs:
    b = 1 + 6 * channel
    data = [r for _, r in indexed]
    start_index = indexed[0][0]
    end_index = indexed[-1][0]
    target = data[0][b]
    tail = [r for r in data if r[0] >= data[-1][0] - 1 + 1e-5]
    tolerance = max(2, abs(target) * .05)  # RPM interpretation only.
    first_motion = next((r[0] - data[0][0] for r in data if abs(r[b + 2]) > 1), None)
    first90 = next((r[0] - data[0][0] for r in data
                    if r[b + 3] * (1 if target > 0 else -1) >= .9 * abs(target)), None)
    sign = 1 if target > 0 else -1
    run = {"channel": "ABCD"[channel], "target": target,
           "start": data[0][0], "end": data[-1][0], "duration": data[-1][0] - data[0][0],
           "samples": len(data), "tail_samples": len(tail),
           "raw_tail": extent([r[b + 2] for r in tail]),
           "filtered_tail": extent([r[b + 3] for r in tail]),
           "pwm_tail": extent([r[b + 4] for r in tail]),
           "integral_tail": extent([r[b + 5] for r in tail]),
           "bias_tail": target - mean(r[b + 3] for r in tail),
           "mae_tail": mean(abs(target - r[b + 3]) for r in tail),
           "within_tolerance_tail": mean(abs(target - r[b + 3]) <= tolerance for r in tail),
           "tolerance_rpm": tolerance,
           "peak_signed_filtered": max(sign * r[b + 3] for r in data),
           "peak_abs_pwm": max(abs(r[b + 4]) for r in data),
           "pwm_300_fraction": mean(abs(r[b + 4]) >= 299 for r in data),
           "pwm_1000_fraction": mean(abs(r[b + 4]) >= 999 for r in data),
           "first_motion_s": first_motion, "first90_s": first90,
           "voltage": extent([r[28] for r in data]),
           "mode_values": sorted(set(r[27] for r in data)),
           "tuning_values": sorted(set(r[31] for r in data)),
           "fault_values": sorted(set(r[25] for r in data)),
           "observed_start": start_index > 0 and
                0 < data[0][0] - rows[start_index - 1][0] <= .031 and
                rows[start_index - 1][b] == 0,
           "following_target": rows[end_index + 1][b] if end_index + 1 < len(rows) else None,
           "following_state": rows[end_index + 1][31] if end_index + 1 < len(rows) else None,
           "last_ramp": data[-1][b + 1]}
    result["runs"].append(run)
out = (Path(sys.argv[2]) if len(sys.argv) > 2 else
       Path(__file__).resolve().parents[1] / "vofa_review_20261006.analysis.json")
out.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
print(json.dumps(result, ensure_ascii=False, indent=2))
