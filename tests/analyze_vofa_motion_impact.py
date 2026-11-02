"""Estimate the displacement of a fitted wheel-speed harmonic; not ground pose."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from analyze_vofa_parameters import read_capture


def estimate(source, analysis, baseline):
    result = json.loads(analysis.read_text(encoding="utf-8"))
    meta, data, indices = read_capture(source, result["source_units"])
    if meta["source_sha256"] != result["source_sha256"]:
        raise ValueError("Capture differs from the response analysis")
    old = json.loads(baseline.read_text(encoding="utf-8"))
    if hashlib.sha256(Path(old["source"]).read_bytes()).hexdigest() != old["source_sha256"]:
        raise ValueError("Baseline source has changed")
    lookup = {int(index+2): i for i, index in enumerate(indices)}
    impact = {**meta, "response_analysis": str(analysis.resolve()),
              "baseline_analysis": str(baseline.resolve()),
              "baseline_source_sha256": old["source_sha256"],
              "confirmed_conditions": {"kp": 700, "ki_per_10ms": 370,
                  "slew_rpm_s": 780, "four_wheels_raised": True,
                  "supply_unchanged": True, "mechanics_unchanged": True,
                  "wheel_type": "mecanum", "nominal_diameter_m": .065,
                  "position_goal": "centimetre level", "sensors": "encoders only",
                  "geometry_and_roller_orientation": "awaiting measurement/confirmation",
                  "basis": "User replies in this chat, not fields in the CSV"},
              "model": {"fit_window": "last ~3s of each complete active segment",
                  "frequency": "fixed at abs(target_RPM)/60",
                  "signal": "50Hz snapshots of 1ms raw encoder speed, not filtered speed",
                  "fit": "offset + sin(2*pi*f*t) + cos(2*pi*f*t)",
                  "position_amplitude_m": "raw_speed_amplitude_RPM * diameter_m / (120*f)",
                  "scope": "Fitted periodic term only; not measured ground motion or a total error bound",
                  "excluded_effects": ["unfitted residual/harmonics", "DC bias", "startup/stop",
                      "1ms speed sampling aliasing", "wheel slip", "effective radius errors",
                      "unknown geometry and roller arrangement", "encoder measurement artefacts"]},
              "groups": []}
    for group in result["synchronous_groups"]:
        rows = data[lookup[group["csv_first_line"]]:lookup[group["csv_last_line"]]+1]
        tail = rows[rows[:, 0] >= rows[-1, 0]-3]
        t = tail[:, 0]-tail[0, 0]
        f = abs(group["target_rpm"])/60
        omega = 2*np.pi*f
        X = np.column_stack([np.ones(len(t)), np.sin(omega*t), np.cos(omega*t)])
        coefficients = np.linalg.lstsq(X, tail[:, [3, 9, 15, 21]], rcond=None)[0]
        fitted = X @ coefficients
        amplitude = np.hypot(coefficients[1], coefficients[2])
        position_amplitude_mm = amplitude*.065/(120*f)*1000
        variance = np.var(tail[:, [3, 9, 15, 21]], axis=0)
        explained = 1-np.mean((tail[:, [3, 9, 15, 21]]-fitted)**2, axis=0)/variance
        entry = {"target_rpm": group["target_rpm"],
                 "csv_first_line": group["csv_first_line"],
                 "start_s": group["start_s"], "stop_s": group["stop_s"],
                 "nominal_frequency_hz": f, "fit_samples": len(t),
                 "fit_duration_s": float(t[-1]), "raw_fit_coefficients_RPM": coefficients.tolist(),
                 "wheels": {}, "historical_comparisons": []}
        for i, channel in enumerate("ABCD"):
            run = next(r for r in result["runs"] if r["csv_first_line"]==group["csv_first_line"] and r["channel"]==channel)
            entry["wheels"][channel] = {
                "raw_fitted_amplitude_rpm": float(amplitude[i]),
                "raw_fit_variance_explained_fraction": float(explained[i]),
                "fitted_position_amplitude_mm": float(position_amplitude_mm[i]),
                "fitted_position_peak_to_peak_mm": float(2*position_amplitude_mm[i]),
                "filtered_last_2s": run["filtered_window_statistics"]["last_2s"],
                "filtered_last_1s_peak_to_peak_rpm": run["filtered_tail_rpm"]["peak_to_peak"],
                "filtered_best_single_frequency_fit": run["periodic_fit_last_3s"],
                "filtered_2pct_settle_s": run["filtered_settling"]["2pct"]["settle_s"]}
            for prior in old["runs"]:
                if prior["channel"]==channel and prior["target_rpm"]==group["target_rpm"]:
                    fit = run["periodic_fit_last_3s"]
                    old_fit = prior["periodic_fit_last_3s"]
                    entry["historical_comparisons"].append({"channel": channel,
                        "old_csv_first_line": prior["csv_first_line"],
                        "old_filtered_amplitude_rpm": old_fit["amplitude_rpm"],
                        "new_filtered_amplitude_rpm": fit["amplitude_rpm"],
                        "amplitude_change_pct": (fit["amplitude_rpm"]/old_fit["amplitude_rpm"]-1)*100})
        impact["groups"].append(entry)
    impact["maximum_recorded_pwm_permille"] = float(np.max(abs(data[:, [5, 11, 17, 23]])))
    impact["faults"] = sorted(set(int(x) for x in data[:, 25]))
    impact["fault_channels"] = sorted(set(int(x) for x in data[:, 26]))
    impact["decision"] = {"advance_to": "low-speed floor distance calibration with cumulative encoder travel",
        "basis": "No recorded fault/saturation/runaway, repeatable per-revolution ripple, small fitted periodic displacement",
        "not_established": "centimetre absolute positioning, mechanical root cause, floor load/slip behaviour"}
    return impact, result, data, lookup


def render_plot(path, impact, result, data, lookup):
    from reportlab.graphics.shapes import Drawing, String, Rect, Line
    from reportlab.graphics.charts.lineplots import LinePlot
    from reportlab.graphics import renderSVG
    from reportlab.lib.colors import HexColor
    from reportlab.pdfbase import pdfmetrics
    from reportlab.pdfbase.ttfonts import TTFont
    font = "YaHei"
    pdfmetrics.registerFont(TTFont(font, "C:/Windows/Fonts/msyh.ttc"))
    colors = ["#16a34a", "#2563eb", "#e11d48", "#7c3aed", "#64748b"]
    drawing = Drawing(1120, 840)
    drawing.add(Rect(0, 0, 1120, 840, fillColor=HexColor("#ffffff"), strokeColor=None))
    drawing.add(String(34, 801, "新四轮测试：实测速度与周期位移估算", fontName=font, fontSize=20))

    def panel(x, y, title, series, labels, xmin, xmax, xstep, ymin, ymax, ystep, unit, foot):
        drawing.add(String(x, y+300, title, fontName=font, fontSize=13))
        plot = LinePlot(); plot.x, plot.y, plot.width, plot.height = x+42, y, 440, 215
        plot.data = series
        plot.xValueAxis.valueMin, plot.xValueAxis.valueMax, plot.xValueAxis.valueStep = xmin, xmax, xstep
        plot.yValueAxis.valueMin, plot.yValueAxis.valueMax, plot.yValueAxis.valueStep = ymin, ymax, ystep
        for axis in [plot.xValueAxis, plot.yValueAxis]:
            axis.labels.fontName, axis.labels.fontSize = font, 9
            axis.strokeColor, axis.gridStrokeColor = HexColor("#94a3b8"), HexColor("#e2e8f0")
            axis.visibleGrid = True
        for i in range(len(series)):
            plot.lines[i].strokeColor, plot.lines[i].strokeWidth = HexColor(colors[i]), 1.3
        drawing.add(plot)
        drawing.add(String(x, y+238, unit, fontName=font, fontSize=10))
        for i, label in enumerate(labels):
            xx = x+42+i*87
            drawing.add(Line(xx, y+268, xx+17, y+268, strokeColor=HexColor(colors[i]), strokeWidth=2))
            drawing.add(String(xx+23, y+264, label, fontName=font, fontSize=10))
        drawing.add(String(x+42, y-34, "距首次非零目标（s）", fontName=font, fontSize=10))
        drawing.add(String(x, y-59, foot, fontName=font, fontSize=10, fillColor=HexColor("#475569")))

    def rows_for(target):
        group = next(g for g in result["synchronous_groups"] if g["target_rpm"]==target)
        return data[lookup[group["csv_first_line"]]:lookup[group["csv_last_line"]]+1]

    for x, target, title in [(34, 90, "+90RPM第一组：实测滤波速度误差"),
                              (585, -90, "−90RPM：实测滤波速度误差")]:
        rows = rows_for(target); t = rows[:, 0]-rows[0, 0]; selected = t >= 2-1e-5
        series = [list(zip(t[selected], rows[selected, col]-target)) for col in [4, 10, 16, 22]]
        panel(x, 480, title, series, list("ABCD"), 2, 5, .5, -8, 8, 2, "误差（RPM）",
              "A/C周期波动明显；B/D接近目标。曲线来自CSV。")
    rows = rows_for(300); t = rows[:, 0]-rows[0, 0]; selected = t <= 2+1e-5
    series = [list(zip(t[selected], rows[selected, col])) for col in [4, 10, 16, 22]]
    series.append([(0, 300), (2, 300)])
    panel(34, 100, "+300RPM：实测启动响应", series, list("ABCD")+["目标"],
          0, 2, .4, 0, 320, 80, "转速（RPM）", "四轮持续满足滤波±2%：约1.58秒。")
    group = next(g for g in impact["groups"] if g["target_rpm"]==-90)
    rows = rows_for(-90); window = rows[rows[:, 0] >= rows[-1, 0]-3]
    t = window[:, 0]-rows[0, 0]; local_t = t-t[0]
    omega = 2*math.pi*group["nominal_frequency_hz"]
    coefficient = np.array(group["raw_fit_coefficients_RPM"])
    position_mm = (-np.cos(omega*local_t[:, None])*coefficient[1] +
                   np.sin(omega*local_t[:, None])*coefficient[2]) * (.065/(120*group["nominal_frequency_hz"])*1000)
    series = [list(zip(t, position_mm[:, i])) for i in range(4)]
    panel(585, 100, "−90RPM：单轮周期位移模型（非落地实测）", series, list("ABCD"),
          2, 5, .5, -2.5, 2.5, 1, "零均值周期位移（mm）",
          "仅积分拟合转频项；不含打滑、偏差及残余波动。")
    drawing.add(String(34, 14, "65mm轮径，50Hz采集。前三图为显示滤波速度；右下用原始速度转频拟合项估算。", fontName=font, fontSize=10))
    path.write_text(renderSVG.drawToString(drawing).replace("YaHei", "Microsoft YaHei"), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("analysis", type=Path)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--plot", type=Path)
    args = parser.parse_args()
    impact, result, data, lookup = estimate(args.source, args.analysis, args.baseline)
    args.output.write_text(json.dumps(impact, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    if args.plot:
        render_plot(args.plot, impact, result, data, lookup)
    for group in impact["groups"]:
        print(f'{group["target_rpm"]:+.0f}RPM at {group["start_s"]:.3f}s: '
              f'C fitted periodic position amplitude {group["wheels"]["C"]["fitted_position_amplitude_mm"]:.3f}mm')
    print("MODEL ESTIMATE ONLY: source SHA256", impact["source_sha256"])


if __name__ == "__main__":
    main()
