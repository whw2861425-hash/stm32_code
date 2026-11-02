"""Summarize actual bench captures; plot with ReportLab's standard LinePlot."""
import argparse
import json
from pathlib import Path

from pid_bench_metrics import WHEELS


def summarize(capture):
    sweeps = [p for p in capture['phases'] if p['label'].startswith('rep') and 'metrics' in p]
    summary = []
    for speed in sorted({abs(p['rpm']) for p in sweeps}):
        phases = [p for p in sweeps if abs(p['rpm']) == speed]
        wheels = []
        for ch, name in enumerate(WHEELS):
            results = [p['metrics']['wheels'][ch] for p in phases]
            repeat_spreads = []
            for sign in (-1, 1):
                means = [p['metrics']['wheels'][ch]['mean_rpm_count_delta']
                         for p in phases if p['rpm']*sign > 0]
                if len(means) > 1:
                    repeat_spreads.append(max(means)-min(means))
            wheels.append({'wheel': name,
                'max_abs_mean_error_rpm': max(abs(r['mean_error_rpm']) for r in results),
                'max_speed_100ms_std_rpm': max(r['speed_100ms_std_rpm'] for r in results),
                'max_speed_100ms_peak_to_peak_rpm': max(r['speed_100ms_peak_to_peak_rpm'] for r in results),
                'max_filtered_overshoot_percent': max(r['filtered_overshoot_percent'] for r in results),
                'settled_runs': sum(r['settled_with_1s_observation'] for r in results),
                'total_runs': len(results),
                'max_settling_s': max((r['filtered_settle_5pct_or_1rpm_s'] for r in results
                    if r['filtered_settle_5pct_or_1rpm_s'] is not None), default=None),
                'max_repeat_mean_difference_rpm': max(repeat_spreads, default=None),
                'max_tail_pwm_abs_permille': max(r['tail_pwm_peak_abs_permille'] for r in results),
                'quality_ok': all(r['mean_tracking_ok'] and r['ripple_ok'] and
                                  r['settled_with_1s_observation'] for r in results)})
        summary.append({'speed_rpm': speed, 'runs': len(phases), 'wheels': wheels,
            'max_four_wheel_mean_spread_rpm': max(p['metrics']['four_wheel_mean_spread_rpm']
                                                 for p in phases),
            'quality_ok': all(p['metrics']['quality_ok'] for p in phases)})
    return summary


def plot(capture, output):
    from reportlab.graphics.shapes import Drawing, String, Line
    from reportlab.graphics.charts.lineplots import LinePlot
    from reportlab.graphics import renderSVG, renderPDF
    from reportlab.lib import colors
    rows = capture['samples']
    first = rows[0]['time_s']
    draw = Drawing(1120, 870)
    draw.add(String(55, 845, 'Four-wheel PI bench: commanded and encoder display RPM',
                    fontName='Helvetica-Bold', fontSize=17))
    draw.add(String(55, 824, 'Wheels lifted; 50 Hz telemetry; current Kp=700, Ki=370/10ms; no gain changes',
                    fontSize=11))
    for ch, name in enumerate(WHEELS):
        bottom = 650 - 195*ch
        chart = LinePlot()
        chart.x, chart.y, chart.width, chart.height = 65, bottom, 1010, 140
        chart.data = [[(r['time_s']-first, r['target'][ch]) for r in rows],
                      [(r['time_s']-first, r['filtered_rpm'][ch]) for r in rows]]
        chart.lines[0].strokeColor = colors.HexColor('#667085')
        chart.lines[0].strokeWidth = .7
        chart.lines[1].strokeColor = colors.HexColor('#007D7E')
        chart.lines[1].strokeWidth = 1
        chart.xValueAxis.valueMin = 0
        chart.xValueAxis.valueMax = rows[-1]['time_s']-first
        chart.yValueAxis.valueMin, chart.yValueAxis.valueMax = -450, 450
        chart.yValueAxis.valueSteps = [-390, -150, 0, 150, 390]
        chart.xValueAxis.labels.fontSize = chart.yValueAxis.labels.fontSize = 8
        draw.add(chart)
        draw.add(String(65, bottom+152, name.replace('_', ' '), fontName='Helvetica-Bold', fontSize=11))
    draw.add(String(900, 12, 'Board time since capture start (s)', fontSize=10))
    draw.add(Line(65, 18, 90, 18, strokeColor=colors.HexColor('#667085')))
    draw.add(String(95, 14, 'Command', fontSize=10))
    draw.add(Line(180, 18, 205, 18, strokeColor=colors.HexColor('#007D7E')))
    draw.add(String(210, 14, 'Filtered encoder RPM', fontSize=10))
    renderSVG.drawToFile(draw, str(output.with_suffix('.svg')))
    # Render the standard chart to a PNG when the bundled PDF renderer exists.
    try:
        import pypdfium2
        document = pypdfium2.PdfDocument(renderPDF.drawToString(draw))
        page = document[0]
        bitmap = page.render(scale=1.3)
        bitmap.to_pil().save(output.with_suffix('.png'))
        bitmap.close()
        page.close()
        document.close()
    except ImportError:
        pass

    detail = Drawing(1120, 750)
    detail.add(String(55, 720, 'Low-speed steady intervals: rep 1, final 2 seconds',
                      fontName='Helvetica-Bold', fontSize=17))
    detail.add(String(55, 699, 'Filtered encoder speed; target line and +/- max(1 RPM, 5%) band; same wheel colors in every panel',
                      fontSize=11))
    palette = ['#D34C32', '#2868B2', '#168A67', '#8C56AC']
    for index, rpm in enumerate((12, -12, 30, -30)):
        phase = next(p for p in capture['phases'] if p['label'] == f'rep1_{rpm:+d}RPM')
        segment = [r for r in rows if phase['first_frame_index'] <= r['frame_index'] <= phase['last_frame_index']]
        tail = [r for r in segment if r['time_s'] >= segment[-1]['time_s']-2]
        zero = tail[0]['time_s']
        x, y = 65 + (index % 2)*550, 405 - (index // 2)*310
        chart = LinePlot()
        chart.x, chart.y, chart.width, chart.height = x, y, 470, 220
        band = max(1, abs(rpm)*.05)
        chart.data = [[(r['time_s']-zero, r['filtered_rpm'][ch]) for r in tail] for ch in range(4)]
        chart.data += [[(0., v), (tail[-1]['time_s']-zero, v)] for v in (rpm, rpm-band, rpm+band)]
        for ch in range(4):
            chart.lines[ch].strokeColor = colors.HexColor(palette[ch])
            chart.lines[ch].strokeWidth = 1.3
        for ch in range(4, 7):
            chart.lines[ch].strokeColor = colors.HexColor('#9299A2')
            chart.lines[ch].strokeWidth = .7
            chart.lines[ch].strokeDashArray = [3, 3]
        chart.xValueAxis.valueMin, chart.xValueAxis.valueMax = 0, 2
        chart.xValueAxis.valueSteps = [0, .5, 1, 1.5, 2]
        chart.yValueAxis.valueMin, chart.yValueAxis.valueMax = rpm-4, rpm+4
        chart.yValueAxis.valueSteps = list(range(rpm-4, rpm+5, 2))
        chart.xValueAxis.labels.fontSize = chart.yValueAxis.labels.fontSize = 9
        detail.add(chart)
        detail.add(String(x, y+239, f'Target {rpm:+d} RPM', fontName='Helvetica-Bold', fontSize=12))
    for ch, label in enumerate(('A left rear', 'B right rear', 'C right front', 'D left front')):
        x = 65 + ch*245
        detail.add(Line(x, 38, x+25, 38, strokeColor=colors.HexColor(palette[ch]), strokeWidth=1.5))
        detail.add(String(x+32, 34, label, fontSize=11))
    detail.add(String(840, 10, 'Time within the steady interval (s)', fontSize=10))
    low_output = output.with_name(output.stem + '_low_speed')
    renderSVG.drawToFile(detail, str(low_output.with_suffix('.svg')))
    try:
        import pypdfium2
        document = pypdfium2.PdfDocument(renderPDF.drawToString(detail))
        page = document[0]
        bitmap = page.render(scale=1.3)
        bitmap.to_pil().save(low_output.with_suffix('.png'))
        bitmap.close()
        page.close()
        document.close()
    except ImportError:
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    args = parser.parse_args()
    capture = json.loads(args.source.read_text(encoding='utf-8'))
    if not capture['completed']:
        raise ValueError('Capture did not complete; do not report full sweep acceptance')
    summary = summarize(capture)
    output = args.source.with_name(args.source.stem + '_analysis')
    output.with_suffix('.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
    lines = ['# 四轮 PI 分档实测数据摘要', '',
        '四轮架空固定；每档正反转各两轮，单段6秒。均值取末2秒累计编码器计数差。', '',
        '表中为同一速度四次运行的最差值；稳定次数以显示速度进入±max(1RPM,5%)后保持至少1秒为准。', '',
        '| 目标绝对值RPM | 轮位 | 最大均值误差RPM | 100ms速度最大标准差RPM | 稳定次数 | 重复均值最大差RPM | 末段PWM峰值‰ | 初步判据 |',
        '|---:|---|---:|---:|---:|---:|---:|---|']
    labels = ['A左后', 'B右后', 'C右前', 'D左前']
    for group in summary:
        for ch, w in enumerate(group['wheels']):
            repeat = w['max_repeat_mean_difference_rpm']
            lines.append(f"| {group['speed_rpm']} | {labels[ch]} | {w['max_abs_mean_error_rpm']:.3f} | "
                f"{w['max_speed_100ms_std_rpm']:.3f} | {w['settled_runs']}/{w['total_runs']} | "
                f"{repeat:.3f} | {w['max_tail_pwm_abs_permille']:.0f} | {'通过' if w['quality_ok'] else '未满足'} |"
                if repeat is not None else f"| {group['speed_rpm']} | {labels[ch]} | — | — | — | — | — | — |")
    lines += ['', '## 每段结果', '', '| 阶段 | A均值 | B均值 | C均值 | D均值 | 四轮均值极差 | 初步判据 |',
              '|---|---:|---:|---:|---:|---:|---|']
    for phase in capture['phases']:
        if 'metrics' not in phase:
            continue
        m = phase['metrics']
        means = ' | '.join(f"{w['mean_rpm_count_delta']:.3f}" for w in m['wheels'])
        lines.append(f"| {phase['label']} | {means} | {m['four_wheel_mean_spread_rpm']:.3f} | "
                     f"{'通过' if m['quality_ok'] else '未满足'} |")
    lines += ['', '初步判据：均值误差≤max(1RPM,2%)；100ms速度标准差≤max(1.5RPM,3%)；具有稳定观察段。',
              '判据是工程筛查标准，完整自检通过与调速性能达标分开记录。', '',
              '数据边界：无外部转速计，无地面/带载验证；50Hz和显示滤波不能证明1kHz速度纹波与快速峰值。',
              '连续降速/换向的峰值含上一工作点，不能直接作为上升阶跃超调。', '',
              f"原始采集：`{args.source.name}`。"]
    output.with_suffix('.md').write_text('\n'.join(lines)+'\n', encoding='utf-8')
    plot(capture, output)
    print(json.dumps({'analysis': str(output), 'groups': summary}, ensure_ascii=False))


if __name__ == '__main__':
    main()
