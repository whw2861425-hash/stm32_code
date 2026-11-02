"""Offline analysis of the manually exported VOFA capture; never controls hardware."""
import csv
import json
from pathlib import Path
from statistics import mean, pstdev

root = Path(__file__).resolve().parents[1] / 'data'
with (root / "vofa_capture_20261006.csv").open(encoding="utf-8-sig", newline="") as f:
    rows = [[float(v) for v in row] for row in list(csv.reader(f))[1:]]
assert rows and all(len(r) == 32 for r in rows)
runs = []
for channel in range(4):
    b = 1 + 6 * channel
    active = []
    for row in rows:
        if active and (row[b] != active[-1][b] or row[0] - active[-1][0] > .1 or row[0] < active[-1][0]):
            runs.append((channel, active))
            active = []
        if row[b] != 0:
            active.append(row)
    if active:
        runs.append((channel, active))

def summarize(values):
    return {"min": min(values), "max": max(values), "mean": mean(values)}

stats = {"count": len(rows), "runs": []}
for channel, data in runs:
    b = 1 + channel * 6
    tail = [r for r in data if r[0] >= data[-1][0] - 1]
    feedback = [r[b+3] for r in tail]
    target = data[0][b]
    stats["runs"].append({
        "ch": "ABCD"[channel], "start": data[0][0], "end": data[-1][0],
        "n": len(data), "target": target, "tailN": len(tail),
        "raw": summarize([r[b+2] for r in tail]),
        "filtered": summarize(feedback), "pwm": summarize([r[b+4] for r in tail]),
        "integral": summarize([r[b+5] for r in tail]),
        "error": target-mean(feedback), "std": pstdev(feedback),
        "mae": mean([abs(target-v) for v in feedback]),
        "within2": sum(abs(target-v) <= 2 for v in feedback)/len(feedback),
        "peakPWM": max(abs(r[b+4]) for r in data),
        "peakRPM": max(r[b+3] for r in data),
        "first27": next((r[0]-data[0][0] for r in data if r[b+3] >= 27), None),
        "voltage": summarize([r[28] for r in data]),
        "faults": sorted(set(r[25] for r in data)),
    })
stats["meta"] = {
    "faults": sorted(set(r[25] for r in rows)),
    "faultRows": sum(r[25] != 0 for r in rows),
    "voltage": summarize([r[28] for r in rows]),
    "invalidVoltage": sum(r[29] != 1 for r in rows),
    "discontinuities": [{"index": i, "from": rows[i-1][0], "to": rows[i][0],
                          "delta": rows[i][0]-rows[i-1][0]}
                         for i in range(1, len(rows))
                         if rows[i][0]-rows[i-1][0] < 0 or rows[i][0]-rows[i-1][0] > .031],
}
(root / "vofa_analysis_20261006.json").write_text(json.dumps(stats, ensure_ascii=False, indent=2), encoding="utf-8")
out = ["# VOFA 实测数据分析（2026-10-06）", "", '**版本标记：本记录采集于旧版5ms、RPM/‰及旧PI参数；后续10ms/m/s/计数版本不会改变历史数据单位，建议中的“当前PI”指采集时旧版。**', "", "数据来自当前 VOFA+ 缓冲区导出的 32 通道 CSV，共 30,889 帧。仅 A 路出现非零目标，均为 +30 RPM；B/C/D 本次没有运行数据。记录包含时间归零及较大接收间隔，不能按一条连续实验处理。以下按每段连续运行记录末尾约 1 秒（51 帧）的滤波 RPM 统计。", "", "| 记录 | 控制器时间 / s | 记录长度 / s | 末段平均 RPM | 目标减平均 / RPM | 末段范围 / RPM | 平均 PWM / ‰ | 末段处于 ±2 RPM 比例 |", "|---|---|---|---|---|---|---|---|"]
for i, run in enumerate(stats["runs"], 1):
    out.append(f"| {i} | {run['start']:.3f}–{run['end']:.3f} | {run['end']-run['start']:.2f} | {run['filtered']['mean']:.2f} | {run['error']:.2f} | {run['filtered']['min']:.2f}–{run['filtered']['max']:.2f} | {run['pwm']['mean']:.1f} | {run['within2']*100:.1f}% |")
out += ["", "## 判断", "", "- 最新完整 5 秒记录末尾平均 29.55 RPM，平均偏差 0.45 RPM（1.5%），末段平均绝对误差 0.81 RPM；末段仍有 4/51 个采样超出 ±2 RPM，所以不能据此确认持续满足稳定性验收。", "- 最新记录中，滤波转速首次达到 27 RPM 是记录起点后约 3.56 秒。先前读到的 23.4–23.6 RPM 位于这次测试中间阶段，不能当成稳态误差。", "- 四次记录 PWM 峰值 90、91、90、87‰，均低于当前 300‰ 上限。未发现输出饱和；此次无需据这些数据提高输出上限。", "- 第 2 次末段平均 26.97 RPM，波动 23.43–31.52 RPM，重复表现不一致。第 3 段仅记录约 3.2 秒，其开始可能漏录，不能据其长度判断测试被提前停止。", "- 所有导出帧故障位均为 0，最后目标/PWM 为 0，模式为停止，简测状态为完成。故障未触发不等于已验证保护动作。", "- 用户已确认：12V 电源已打开，电压采样尚未接线。因此本次电压通道全部排除出供电分析，显示的约 3.7V 不能代表实际电源电压。ADC 有效标志为 1 仅表示转换有效且及时，不能检测外部采样线是否接入。转速、PWM 和故障数据的分析仍有效。", "", "## 下一步简测", "", "1. 需要启用电压监测时，先断电，将 D24A 的 J6.1 接至 STM32 PA4，并确认两板共地；不要将 12V 电源直接接到 PA4。上电后用万用表核对电源输入和 J6.1 对 GND 的电压，按当前 10kΩ/1kΩ 分压假设，12V 输入时 J6.1 约为 1.09V。电压采样未接也可以继续速度简测，暂时忽略 I28/I29。", "2. 保持当前 PI 和 300‰ 上限，架空逐路进行 +30、-30 RPM 各 5 秒简测；每次记录目标、滤波 RPM、PWM 和故障；电压通道接线并核对后再纳入记录。通道号 A/B/C/D 为 0/1/2/3。", "3. 在 Keil Watch 设置 g_tuning_channel、g_tuning_rpm，再将 g_tuning_request_seq 增加 1；保持 Run 状态，等 g_tuning_state=2 后再发下一次请求。仅修改 RPM 不会启动；全停可设置 g_motor_stop_request=1。", "4. 对比末尾 1 秒平均误差、波动范围及正反方向。如果重复仍偏差较大，再核对供电、负载和实际 PI 参数，随后逐路调参；此次分析没有改动固件或 PI 参数。", "", "## 数据局限", "", "记录内含复位、断流或调试暂停形成的时间跳变；第 3 段开头记录不完整。没有外部转速计、电源实测或负载信息。RPM 的绝对准确性仍依赖 22569 计数/输出轴圈的配置和实际编码器参数。"]
(root / "reports").mkdir(exist_ok=True)
(root / "reports" / "VOFA当前数据分析_20261006.md").write_text("\n".join(out) + "\n", encoding="utf-8")
print("Analyzed", len(rows), "frames; generated report.")
