"""Analyze native or RPM VOFA captures without changing source data or firmware."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np

MPS_PER_RPM = math.pi * .065 / 60
STATUS_BOUNDS = {25: 7, 26: 15, 27: 2, 29: 1, 30: 5, 31: 5}


def read_capture(path, units):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.reader(stream)
        header = next(reader)
        rows = np.array([[float(v) for v in row] for row in reader if row])
    channel_count = len(header)
    if (channel_count not in (32, 36, 41) or
            header != [f"I{i}" for i in range(channel_count)] or
            rows.ndim != 2 or rows.shape[1] != channel_count):
        raise ValueError("Expected I0..I31, I0..I35 or I0..I40 telemetry layout")
    valid = np.isfinite(rows).all(axis=1)
    issues = []
    bounds = {**STATUS_BOUNDS, **({40: 1} if channel_count == 41 else {})}
    for i, row in enumerate(rows):
        bad = [f"I{k}={row[k]}" for k, limit in bounds.items()
               if not math.isfinite(row[k]) or row[k] < 0 or row[k] > limit or
               abs(row[k] - round(row[k])) > 1e-7]
        if not valid[i] or bad:
            valid[i] = False
            issues.append({"csv_line": i + 2, "status_issues": bad,
                           "nonfinite": not bool(np.isfinite(row).all())})
    data = rows.copy()
    if units == "native":
        for axis in range(4):
            b = 1 + 6 * axis
            data[:, b:b+4] /= MPS_PER_RPM
            data[:, b+4:b+6] /= 16.8
    # Keep source line numbers and discontinuities, rather than joining across
    # removed rows, CPU resets, target changes, or missing telemetry.
    indices = np.flatnonzero(valid)
    good = data[valid]
    breaks = []
    for i in range(1, len(good)):
        dt = good[i, 0] - good[i-1, 0]
        if indices[i] != indices[i-1] + 1 or not 0 < dt <= .031:
            breaks.append({"csv_line": int(indices[i]+2), "from_s": float(good[i-1, 0]),
                           "to_s": float(good[i, 0]), "dt_s": float(dt)})
    return {"source": str(path.resolve()), "source_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
            "source_units": units, "source_channels": channel_count,
            "encoder_distance_units": "m" if channel_count >= 36 else None,
            "pose_units": {"x": "m", "y": "m", "yaw": "rad", "time": "s"} if channel_count == 41 else None,
            "source_rows": len(rows), "valid_rows": len(good),
            "excluded_rows": issues, "breaks": breaks}, good, indices


def statistics(values):
    return {"mean": float(np.mean(values)), "min": float(np.min(values)),
            "max": float(np.max(values)), "std": float(np.std(values)),
            "peak_to_peak": float(np.ptp(values))}


def settling(t, values, target, band):
    outside = np.flatnonzero(abs(values-target) > band)
    after = int(outside[-1])+1 if outside.size else 0
    if after >= len(t):
        return {"settle_s": None, "candidate_s": None, "remaining_s": 0,
                "reason": "last recorded sample outside band"}
    remaining = float(t[-1]-t[after])
    return {"settle_s": float(t[after]) if remaining >= .5-1e-5 else None,
            "candidate_s": float(t[after]), "remaining_s": remaining,
            "reason": "ok" if remaining >= .5-1e-5 else "less than 0.5s remains"}


def runs_from_capture(data, indices):
    runs = []
    for axis in range(4):
        b = 1 + 6 * axis
        active = None
        intervals = []
        for i, row in enumerate(data):
            boundary = i and (row[b] != data[i-1, b] or
                               indices[i] != indices[i-1]+1 or
                               not 0 < row[0]-data[i-1, 0] <= .031)
            if active is not None and boundary:
                intervals.append((active, i)); active = None
            if row[b] != 0 and active is None:
                active = i
        if active is not None:
            intervals.append((active, len(data)))
        for start, end in intervals:
            r = data[start:end]
            t = r[:, 0]-r[0, 0]
            nominal = round(float(r[0, b]), 3)
            sign = 1 if nominal > 0 else -1
            observed = bool(start > 0 and indices[start] == indices[start-1]+1 and
                            0 < r[0, 0]-data[start-1, 0] <= .031 and data[start-1, b] == 0)
            tail = r[r[:, 0] >= r[-1, 0]-1+1e-5]
            moving = (abs(r[:, b+1]) > .01) & (abs(r[:, b+1]) < abs(nominal)-.01)
            slope = None
            command_start = None
            if np.count_nonzero(moving) >= 3:
                coef = np.polyfit(r[moving, 0]-r[0, 0], abs(r[moving, b+1]), 1)
                slope = float(coef[0])
                command_start = float(r[0, 0]-coef[1]/coef[0])
            settle = {}
            for label, band in [("5pct", abs(nominal)*.05), ("2pct", abs(nominal)*.02), ("2rpm", 2)]:
                measured = settling(t, r[:, b+3], nominal, band)
                measured["band_rpm"] = band
                measured["time_origin_complete"] = observed
                if not observed:
                    measured["from_first_available_sample_s"] = measured["settle_s"]
                    measured["settle_s"] = None
                    measured["reason"] = "start not observed; full response time unavailable"
                settle[label] = measured
            first90 = np.flatnonzero(sign*r[:, b+3] >= .9*abs(nominal))
            first_motion = np.flatnonzero(abs(r[:, b+2]) > 1)
            ramp_done = np.flatnonzero(abs(r[:, b+1]-nominal) < .001)
            fault_values = sorted(set(int(v) for v in r[:, 25]))
            result = {"channel": "ABCD"[axis], "target_rpm": nominal,
                      "target_converted_exact_rpm": float(r[0, b]),
                      "start_s": float(r[0, 0]), "end_s": float(r[-1, 0]),
                      "duration_s": float(t[-1]), "samples": len(r),
                      "csv_first_line": int(indices[start]+2), "csv_last_line": int(indices[end-1]+2),
                      "observed_start": observed, "measured_ramp_rpm_s": slope,
                      "inferred_command_start_s": command_start,
                      "ramp_done_from_first_target_s": float(t[ramp_done[0]]) if observed and ramp_done.size else None,
                      "first_motion_s": float(t[first_motion[0]]) if observed and first_motion.size else None,
                      "filtered_first90_s": float(t[first90[0]]) if observed and first90.size else None,
                      "filtered_settling": settle,
                      "filtered_tail_rpm": statistics(tail[:, b+3]),
                      "raw_tail_rpm": statistics(tail[:, b+2]),
                      "pwm_tail_permille": statistics(tail[:, b+4]),
                      "filtered_tail_bias_rpm": float(np.mean(tail[:, b+3])-nominal),
                      "filtered_tail_mae_rpm": float(np.mean(abs(tail[:, b+3]-nominal))),
                      "tail_samples": len(tail),
                      "tail_within_5pct": float(np.mean(abs(tail[:, b+3]-nominal)<=abs(nominal)*.05)),
                      "tail_within_2pct": float(np.mean(abs(tail[:, b+3]-nominal)<=abs(nominal)*.02)),
                      "tail_within_2rpm": float(np.mean(abs(tail[:, b+3]-nominal)<=2)),
                      "filtered_overshoot_pct": max(0., float(np.max(sign*r[:, b+3])/abs(nominal)-1))*100,
                      "raw_overshoot_pct": max(0., float(np.max(sign*r[:, b+2])/abs(nominal)-1))*100,
                      "peak_abs_pwm_permille": float(np.max(abs(r[:, b+4]))),
                      "pwm_saturation_fraction": float(np.mean(abs(r[:, b+4])>=999.5)),
                      "fault_values": fault_values,
                      "following_target_rpm": float(data[end, b]) if end < len(data) else None,
                      "following_tuning_state": int(data[end, 31]) if end < len(data) else None}
            if axis == 2:
                steady = r[r[:, 0] >= r[-1, 0]-3]
                if len(steady) >= 100:
                    tt = steady[:, 0]-steady[0, 0]
                    yy = steady[:, b+3]
                    best = None
                    for freq in np.arange(.5, 15.001, .025):
                        matrix = np.column_stack([np.ones(len(tt)),
                                                  np.sin(2*np.pi*freq*tt), np.cos(2*np.pi*freq*tt)])
                        coef = np.linalg.lstsq(matrix, yy, rcond=None)[0]
                        mse = float(np.mean((yy-matrix@coef)**2))
                        if best is None or mse < best[0]:
                            best = mse, freq, coef
                    result["steady_periodic_component"] = {
                        "observation_s": float(tt[-1]), "frequency_hz": float(best[1]),
                        "period_s": float(1/best[1]),
                        "amplitude_rpm": float(np.hypot(best[2][1], best[2][2])),
                        "variance_explained_fraction": float(1-best[0]/np.var(yy)),
                        "nominal_output_shaft_hz": abs(nominal)/60}
            runs.append((result, r, b))
    return sorted(runs, key=lambda x: x[0]["csv_first_line"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--units", choices=["native", "rpm"], required=True)
    parser.add_argument("--baseline", type=Path)
    parser.add_argument("--plot", type=Path)
    args = parser.parse_args()
    result, data, indices = read_capture(args.source, args.units)
    runs = runs_from_capture(data, indices)
    result["runs"] = [r[0] for r in runs]
    result["normalization"] = {"wheel_diameter_m": .065, "mps_per_rpm": MPS_PER_RPM,
                               "reference_counts_per_permille": 16.8}
    dt = np.diff(data[:, 0])
    result["median_sample_dt_s"] = float(np.median(dt[(dt>0)&(dt<=.031)]))
    result["valid_time_extent_s"] = [float(data[0, 0]), float(data[-1, 0])]
    result["valid_fault_values"] = sorted(set(int(v) for v in data[:, 25]))
    result["valid_fault_channels"] = sorted(set(int(v) for v in data[:, 26]))
    result["last_valid_frame"] = data[-1].tolist()
    result["voltage_channel_v"] = statistics(data[:, 28])
    result["voltage_interpretation"] = "Unverified until PA4 wiring and calibration are confirmed"
    result["scope"] = "Read-only capture analysis; no firmware, flashing or motor commands"
    old_runs = []
    if args.baseline:
        provenance, old, old_indices = read_capture(args.baseline, "rpm")
        old_runs = runs_from_capture(old, old_indices)
        result["baseline_provenance"] = provenance
        result["matched_historical_comparisons"] = []
        for new, _, _ in runs:
            for before, _, _ in old_runs:
                if before["channel"] == new["channel"] and before["target_rpm"] == new["target_rpm"]:
                    comparison = {"channel": new["channel"], "target_rpm": new["target_rpm"],
                                  "old_csv_first_line": before["csv_first_line"],
                                  "new_csv_first_line": new["csv_first_line"]}
                    for metric in ["5pct", "2pct"]:
                        old_value = before["filtered_settling"][metric]["settle_s"]
                        new_value = new["filtered_settling"][metric]["settle_s"]
                        comparison[metric] = {"old_s": old_value, "new_s": new_value,
                                              "reduction_s": old_value-new_value if old_value is not None and new_value is not None else None,
                                              "reduction_pct": (1-new_value/old_value)*100 if old_value and new_value is not None else None}
                    result["matched_historical_comparisons"].append(comparison)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if args.plot:
        render_plot(args.plot, runs, old_runs)


def render_plot(path, runs, old_runs):
    # Use the bundled standard chart library; export SVG for Sharp rasterizing.
    from reportlab.graphics.shapes import Drawing, String, Rect, Line
    from reportlab.graphics.charts.lineplots import LinePlot
    from reportlab.graphics import renderSVG
    from reportlab.lib.colors import HexColor
    from reportlab.pdfbase import pdfmetrics
    from reportlab.pdfbase.ttfonts import TTFont
    font = "YaHei"
    pdfmetrics.registerFont(TTFont(font, "C:/Windows/Fonts/msyh.ttc"))
    drawing = Drawing(1120, 430)
    drawing.add(Rect(0, 0, 1120, 430, fillColor=HexColor("#ffffff"), strokeColor=None))
    drawing.add(String(34, 390, "参数修改后的速度响应与稳态波动", fontName=font, fontSize=20))

    def panel(x, title, data_series, labels, colors, xmin, xmax, ymin, ymax, step):
        drawing.add(String(x, 350, title, fontName=font, fontSize=13))
        plot = LinePlot()
        plot.x, plot.y, plot.width, plot.height = x+42, 102, 445, 200
        plot.data = data_series
        plot.xValueAxis.valueMin, plot.xValueAxis.valueMax = xmin, xmax
        plot.xValueAxis.valueStep = (xmax-xmin)/5
        plot.yValueAxis.valueMin, plot.yValueAxis.valueMax = ymin, ymax
        plot.yValueAxis.valueStep = step
        for axis in [plot.xValueAxis, plot.yValueAxis]:
            axis.labels.fontName, axis.labels.fontSize = font, 9
            axis.strokeColor = HexColor("#94a3b8")
            axis.gridStrokeColor = HexColor("#e2e8f0")
            axis.visibleGrid = True
        for i, color in enumerate(colors):
            plot.lines[i].strokeColor = HexColor(color)
            plot.lines[i].strokeWidth = 1.7
        drawing.add(plot)
        drawing.add(String(x+42, 73, "时间（s）", fontName=font, fontSize=10))
        drawing.add(String(x, 312, "RPM", fontName=font, fontSize=10))
        for i, (label, color) in enumerate(zip(labels, colors)):
            xx = x+42+i*155
            drawing.add(Line(xx, 328, xx+22, 328, strokeColor=HexColor(color), strokeWidth=2))
            drawing.add(String(xx+28, 323, label, fontName=font, fontSize=10))

    new_d, r, b = next(item for item in runs if item[0]["channel"] == "D" and item[0]["target_rpm"] == 300)
    _, old_r, old_b = next(item for item in old_runs if item[0]["channel"] == "D" and item[0]["target_rpm"] == 300)
    old_t = old_r[:, 0]-old_r[0, 0]
    new_t = r[:, 0]-r[0, 0]
    panel(34, "D路 +300RPM：修改前后启动过程", [
        list(zip(old_t[old_t<=2], old_r[old_t<=2, old_b+3])),
        list(zip(new_t[new_t<=2], r[new_t<=2, b+3])), [(0., 300.), (2., 300.)]],
        ["历史实测", "本次实测", "目标"], ["#d97706", "#2563eb", "#64748b"], 0, 2, 0, 320, 80)
    c_info, c_r, c_b = next(item for item in runs if item[0]["channel"] == "C")
    c_tail, d_tail = c_r[-50:], r[-50:]
    panel(585, "C / D路 +300RPM：最后1秒速度误差", [
        list(zip(c_tail[:,0]-c_tail[0,0], c_tail[:,c_b+3]-300)),
        list(zip(d_tail[:,0]-d_tail[0,0], d_tail[:,b+3]-300)), [(0., 0.), (1., 0.)]],
        ["C路", "D路", "零误差"], ["#be123c", "#2563eb", "#64748b"], 0, 1, -5, 5, 2)
    drawing.add(String(34, 36, "50Hz记录，显示滤波速度；启动时间按首次记录非零目标对齐。C路启动段不完整。", fontName=font, fontSize=10, fillColor=HexColor("#475569")))
    svg = renderSVG.drawToString(drawing).replace("YaHei", "Microsoft YaHei")
    path.write_text(svg, encoding="utf-8")


if __name__ == "__main__":
    main()
