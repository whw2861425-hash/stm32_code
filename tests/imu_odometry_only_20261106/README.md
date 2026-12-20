# IMU 仅修正里程计版验证

日期 2026-11-06。用户确认取消 IMU 对电机目标的自动补偿，保留有效 IMU 数据对里程计的修正。

## 当前行为

- `IMU_ENABLE=1`，`RPI_LATERAL_HOLD_ENABLE=0`。四轮速度目标由移动指令生成，IMU 数据不改变目标。
- 里程计继续融合有效航向和角速度，IMU 无数据或姿态被拒绝时使用编码器回退。
- 采集脚本默认仅记录 IMU，静止检查基于编码器。显式 `--heading-hold` 可对匹配固件启用原来的 IMU 检查。
- 通信看门狗、电机故障、PWM 范围和编码器反馈保护继续生效。

## 软件与烧录

全量 [主机回归](host_tests.log) 退出 0，包含 IMU 正常、失效、重锚及非法航向时的非零速度指令验证，并独立编译回归启用航向补偿的配置。RX DMA PASS 13 仍通过。[Keil 编译](keil_build.log) 退出 0，0 错误、0 警告。

通过技能工具链的 HardwareProbe 烧录，确认 halt 后打开 VCP 再恢复内核运行。读回 Flash 的 109504 字节与 AXF 一致，抓到 111 帧有效状态，CRC 和长度错误均为零。控制时基测得比值约 1.001，RTOS 超期为零。末次采样无电机故障、四轮目标和 PWM 均为零。见[烧录及读回记录](flash_verification.json)。

HEX SHA256 为 `5e634acf1ecff5e7ce4c2b5ed7f576d2907208dd07eddbc6c782f1edf840d63c`。匹配 HEX、AXF、MAP 及 Keil 原始日志保存在 [firmware_5e634acf.zip](firmware_5e634acf.zip)。

## 板端通信验证

[零速 NAV 验证](zero_nav_verified/capture.json) 中，IMU 有效掩码为 0、里程计标记为 STALE。零速 NAV 接受计数增加 30，拒绝计数无增量，内部 NAV 模式为 1。停止发帧后看门狗增加一次并进入 STOP。采样全程四轮零目标、零 PWM、无电机故障，RTOS 超期为零。PC 解析 CRC 错误零次，长度异常一次。

初次 [UART 零速检查](zero_nav_link.json) 把“状态帧出现 NAV”误设为通过条件。固件按实际电机空闲状态回报 STOP，即使内部已接受零速 NAV，因此该条件无效。[后续检查](link_hold/capture.json) 使用移动测试的供电门限，在电压遥测约 2.2 V 时停止。最终检查依据真实接受/拒绝计数、内部模式和 PC 回帧，保留前两次原始记录。

本轮没有下发非零速度的实机动作。上述板端结果验证零速命令接收、通信与停车，实际带载移动仍需现场复测。固件对非零指令的 IMU 独立性由主机回归验证。

## 测试工具回放

[静止检查](tool_checks.json) 回放确认默认模式接受无有效 IMU 的静止样本，仍拦截编码器检测到的移动。[运动阶段模拟](tool_phase_checks.json) 确认默认模式下 IMU 无效或报告极大角速度均不触发 IMU 停车，故障、PWM 和回帧保护仍生效，显式 IMU 检查可继续拦截异常样本。
