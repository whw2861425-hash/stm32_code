# 低速方案离线复算

只跑主机。测试文件未加入 Keil 工程。工程根目录下可用下列命令复算。

```powershell
gcc -O2 -std=c11 -ICore/Inc tests/low_speed_review_20261218/threshold_probe.c Core/Src/motor_control.c Core/Src/motor_pi.c -lm -o "$env:TEMP/tb_threshold_probe.exe"
& "$env:TEMP/tb_threshold_probe.exe"
```

每行均从静止重新初始化单轮控制器，编码器固定不动，1 ms 一拍，20 ms 续发相同目标。仅复算首次起动，忽略串口延时和机械动态，不模拟整车、反向或实际打滑。选择的离散测试点只覆盖 3～15 RPM 及 ≥60 RPM，程序中的简化分段仅适用于这些点。零反馈用于模拟尚未破静摩擦的阶段，超过实际起转门槛后的结果无机械意义。

- variant 0 为原控制器，1 仅注入 50‰ 起步初值，2 仅提高 Ki，3 两项同时启用。原控制器在低速已有 2 倍 Ki，试算 3.5 倍以基础 Ki 为基准。预置使用 840 个参考计数，同时初始化 integral 和 output。
- pwm100 和 pwm200 分别是 100 和 200 ms 的 PWM 千分值。t50、t80、t110 是首次达到假设门槛 50、80、110‰ 的毫秒数。所有门槛均非当前车辆实测。
- 前四个目标分别对应纯转 80、150 mrad/s 和纯横移 25、40 mm/s。最后一组为静止直接给 205 mm/s，不能证明低速进入高速时的积分历史相同。
