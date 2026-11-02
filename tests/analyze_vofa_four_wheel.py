"""Enrich an existing unit-normalized capture analysis with four-wheel comparisons."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from analyze_vofa_parameters import read_capture, settling, statistics


def periodic_fit(rows, column):
    window = rows[rows[:, 0] >= rows[-1, 0] - 3]
    if len(window) < 100:
        return None
    tt = window[:, 0] - window[0, 0]
    yy = window[:, column]
    variance = float(np.var(yy))
    if variance == 0:
        return None
    best = None
    for frequency in np.arange(.3, 15.001, .025):
        matrix = np.column_stack([np.ones(len(tt)), np.sin(2*np.pi*frequency*tt),
                                  np.cos(2*np.pi*frequency*tt)])
        coefficients = np.linalg.lstsq(matrix, yy, rcond=None)[0]
        mse = float(np.mean((yy - matrix @ coefficients)**2))
        if best is None or mse < best[0]:
            best = mse, frequency, coefficients
    return {"window_s": float(tt[-1]), "samples": len(window),
            "method": "offset plus single sinusoid, 0.3..15Hz grid; frequency is descriptive, not root-cause proof",
            "frequency_hz": float(best[1]), "amplitude_rpm": float(np.hypot(best[2][1], best[2][2])),
            "variance_explained_fraction": float(1 - best[0]/variance)}


def enrich(source, analysis, confirmed_conditions, prior_analysis=None):
    result = json.loads(analysis.read_text(encoding="utf-8"))
    meta, data, indices = read_capture(source, result["source_units"])
    if meta["source_sha256"] != result["source_sha256"]:
        raise ValueError("Source differs from the analyzed capture")
    targets = data[:, [1, 7, 13, 19]]
    ramps = data[:, [2, 8, 14, 20]]
    result["synchronization"] = {
        "target_max_disagreement_rpm": float(np.max(np.ptp(targets, axis=1))),
        "ramp_max_disagreement_rpm": float(np.max(np.ptp(ramps, axis=1))),
        "telemetry_resolution_s": result["median_sample_dt_s"],
        "interpretation": "Same targets and ramps at observed frames; mechanical or sub-frame start timing is not resolved"}
    if not np.all(targets == targets[:, :1]):
        raise ValueError("Capture includes unequal four-wheel targets; do not group as synchronous tests")
    lookup = {int(line + 2): i for i, line in enumerate(indices)}
    groups = {}
    for run in result["runs"]:
        start = lookup[run["csv_first_line"]]
        end = lookup[run["csv_last_line"]] + 1
        rows = data[start:end]
        column = 4 + 6 * "ABCD".index(run["channel"])
        run["filtered_window_statistics"] = {}
        for seconds in [1, 2, 3, 4]:
            values = rows[rows[:, 0] >= rows[-1, 0]-seconds+1e-5, column]
            run["filtered_window_statistics"][f"last_{seconds}s"] = {
                **statistics(values), "samples": len(values)}
        run["periodic_fit_last_3s"] = periodic_fit(rows, column)
        key = (run["csv_first_line"], run["csv_last_line"], run["target_rpm"])
        groups.setdefault(key, []).append(run)
    summaries = []
    for (first, last, target), runs in sorted(groups.items()):
        if sorted(run["channel"] for run in runs) != list("ABCD"):
            raise ValueError("Synchronous segment is missing wheel data")
        start, end = lookup[first], lookup[last]+1
        rows = data[start:end]
        tail = rows[-50:, [4, 10, 16, 22]]
        span = np.ptp(tail, axis=1)
        observed_stop = bool(end < len(data) and indices[end] == indices[end-1]+1 and
                             0 < data[end, 0]-data[end-1, 0] <= .031 and
                             np.all(data[end, [1, 7, 13, 19]] == 0))
        error = np.max(abs(rows[:, [4, 10, 16, 22]] - target), axis=1)
        combined = settling(rows[:, 0]-rows[0, 0], error, 0, abs(target)*.02)
        if not all(run["observed_start"] for run in runs):
            combined["settle_s"] = None
            combined["reason"] = "complete start not observed"
        summaries.append({"target_rpm": target, "csv_first_line": first, "csv_last_line": last,
                          "samples": len(rows), "start_s": float(rows[0, 0]),
                          "last_active_sample_s": float(rows[-1, 0]),
                          "observed_stop": observed_stop,
                          "stop_s": float(data[end, 0]) if observed_stop else None,
                          "first_target_to_stop_s": float(data[end, 0]-rows[0, 0]) if observed_stop else None,
                          "following_state": int(data[end, 31]) if observed_stop else None,
                          "following_pwm_all_zero": bool(np.all(data[end, [5, 11, 17, 23]] == 0)) if observed_stop else None,
                          "all_wheels_2pct_settling": combined,
                          "tail_interwheel_span_rpm": statistics(span),
                          "tail_B_D_abs_difference_rpm": statistics(abs(tail[:, 1]-tail[:, 3]))})
    result["synchronous_groups"] = summaries
    if prior_analysis:
        prior = json.loads(prior_analysis.read_text(encoding="utf-8"))
        reference = next(run for run in prior["runs"] if run["channel"] == "C" and run["target_rpm"] == 300)
        prior_source = Path(prior["source"])
        if hashlib.sha256(prior_source.read_bytes()).hexdigest() != prior["source_sha256"]:
            raise ValueError("Historical source differs from its analysis")
        result["prior_C300_periodic_reference"] = {
            "analysis": str(prior_analysis.resolve()), "source": prior["source"],
            "source_sha256": prior["source_sha256"], "target_rpm": reference["target_rpm"],
            "frequency_hz": reference["steady_periodic_component"]["frequency_hz"]}
    if confirmed_conditions:
        result["user_confirmed_conditions"] = {"kp": 700, "ki_per_10ms": 370,
                                               "slew_rpm_s": 780, "four_wheels_raised": True,
                                               "supply_same_as_prior_test": True,
                                               "basis": "User reply in this chat; gains and load are not recorded in CSV"}
    analysis.write_text(json.dumps(result, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    return result, data, lookup


def render_plot(path, result, data, lookup):
    from reportlab.graphics.shapes import Drawing, String, Rect, Line, Circle, Polygon
    from reportlab.graphics.charts.lineplots import LinePlot
    from reportlab.graphics import renderSVG
    from reportlab.lib.colors import HexColor
    from reportlab.pdfbase import pdfmetrics
    from reportlab.pdfbase.ttfonts import TTFont
    font = "YaHei"
    pdfmetrics.registerFont(TTFont(font, "C:/Windows/Fonts/msyh.ttc"))
    colors = ["#16a34a", "#2563eb", "#e11d48", "#7c3aed"]
    drawing = Drawing(1120, 870)
    drawing.add(Rect(0, 0, 1120, 870, fillColor=HexColor("#ffffff"), strokeColor=None))
    drawing.add(String(34, 831, "四轮同步实测：速度波动与转频", fontName=font, fontSize=20))

    def panel(x, y, title, series, series_colors, labels, xmin, xmax, xstep, ymin, ymax, ystep, unit):
        drawing.add(String(x, y+310, title, fontName=font, fontSize=13))
        plot = LinePlot()
        plot.x, plot.y, plot.width, plot.height = x+42, y, 445, 230
        plot.data = series
        plot.xValueAxis.valueMin, plot.xValueAxis.valueMax, plot.xValueAxis.valueStep = xmin, xmax, xstep
        plot.yValueAxis.valueMin, plot.yValueAxis.valueMax, plot.yValueAxis.valueStep = ymin, ymax, ystep
        for axis in [plot.xValueAxis, plot.yValueAxis]:
            axis.labels.fontName, axis.labels.fontSize = font, 9
            axis.strokeColor, axis.gridStrokeColor = HexColor("#94a3b8"), HexColor("#e2e8f0")
            axis.visibleGrid = True
        for i, color in enumerate(series_colors):
            plot.lines[i].strokeColor = HexColor(color)
            plot.lines[i].strokeWidth = 1.5 if i < 4 else .9
        drawing.add(plot)
        drawing.add(String(x, y+252, unit, fontName=font, fontSize=10))
        for i, (label, color) in enumerate(zip(labels, series_colors)):
            xx = x+42+i*94
            drawing.add(Line(xx, y+281, xx+19, y+281, strokeColor=HexColor(color), strokeWidth=2))
            drawing.add(String(xx+25, y+277, label, fontName=font, fontSize=10))
        return plot

    def rows_for(target):
        run = next(run for run in result["runs"] if run["channel"] == "A" and run["target_rpm"] == target)
        return data[lookup[run["csv_first_line"]]:lookup[run["csv_last_line"]]+1]

    for x, target, first_t, title in [
            (34, 30, 1, "+30RPM：运行后1～5秒速度误差"),
            (585, 90, 3, "+90RPM：运行后3～5秒速度误差")]:
        rows = rows_for(target)
        tt = rows[:, 0]-rows[0, 0]
        selected = tt >= first_t-1e-5
        series = [list(zip(tt[selected], rows[selected, column]-target)) for column in [4, 10, 16, 22]]
        band = abs(target)*.02
        series += [[(first_t, band), (5, band)], [(first_t, -band), (5, -band)]]
        panel(x, 480, title, series, colors+["#94a3b8", "#94a3b8"],
              ["A", "B", "C", "D", "±2%"], first_t, 5, 1, -6, 6, 2, "误差（RPM）")
        drawing.add(String(x+42, 449, "距首次非零目标（s）", fontName=font, fontSize=10))

    rows = rows_for(-200)
    tt = rows[:, 0]-rows[0, 0]
    selected = tt <= 2.2
    series = [list(zip(tt[selected], -rows[selected, column])) for column in [4, 10, 16, 22]]
    series.append([(0, 200), (2.2, 200)])
    panel(34, 95, "−200RPM：启动响应（沿目标方向）", series, colors+["#64748b"],
          ["A", "B", "C", "D", "目标"], 0, 2.2, .4, 0, 210, 50, "转速绝对值（RPM）")
    drawing.add(String(76, 64, "距首次非零目标（s）", fontName=font, fontSize=10))

    plot = panel(585, 95, "A / C波动频率随输出轴转速变化", [[(0, 0), (300, 5)]], ["#64748b"],
                 ["理论转频"], 0, 300, 100, 0, 5.5, 1, "频率（Hz）")
    for run in result["runs"]:
        if run["channel"] not in "AC" or not run["periodic_fit_last_3s"]:
            continue
        x = plot.x+abs(run["target_rpm"])/300*plot.width
        y = plot.y+run["periodic_fit_last_3s"]["frequency_hz"]/5.5*plot.height
        is_a = run["channel"] == "A"
        drawing.add(Circle(x, y, 5 if is_a else 3, fillColor=None if is_a else HexColor(colors[2]),
                           strokeColor=HexColor(colors[0 if is_a else 2]), strokeWidth=1.5))
    labels = [(737, "A 本批", colors[0]), (837, "C 本批", colors[2])]
    reference = result.get("prior_C300_periodic_reference")
    if reference:
        x = plot.x+abs(reference["target_rpm"])/300*plot.width
        y = plot.y+reference["frequency_hz"]/5.5*plot.height
        drawing.add(Polygon([x, y+5, x-5, y-4, x+5, y-4], fillColor=HexColor("#d97706"), strokeColor=None))
        labels.append((937, "C 历史单轮", "#d97706"))
    for xx, label, color in labels:
        drawing.add(Circle(xx, 376, 3, fillColor=HexColor(color), strokeColor=None))
        drawing.add(String(xx+10, 372, label, fontName=font, fontSize=10))
    drawing.add(String(627, 64, "目标转速绝对值（RPM）", fontName=font, fontSize=10))
    caption = "50Hz记录，曲线为显示滤波速度。频率为最后约3秒单正弦拟合。"
    if reference:
        caption += "历史点来自此前C路+300RPM记录。"
    drawing.add(String(34, 20, caption, fontName=font, fontSize=10, fillColor=HexColor("#475569")))
    path.write_text(renderSVG.drawToString(drawing).replace("YaHei", "Microsoft YaHei"), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("analysis", type=Path)
    parser.add_argument("--plot", type=Path)
    parser.add_argument("--confirmed-default-conditions", action="store_true")
    parser.add_argument("--prior-analysis", type=Path)
    args = parser.parse_args()
    result, data, lookup = enrich(args.source, args.analysis, args.confirmed_default_conditions, args.prior_analysis)
    if args.plot:
        render_plot(args.plot, result, data, lookup)
    print(json.dumps({"groups": len(result["synchronous_groups"]), "runs": len(result["runs"]),
                      "synchronization": result["synchronization"],
                      "all_wheels_2pct": [{"target_rpm": group["target_rpm"],
                                           "settle_s": group["all_wheels_2pct_settling"]["settle_s"]}
                                          for group in result["synchronous_groups"]]}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
