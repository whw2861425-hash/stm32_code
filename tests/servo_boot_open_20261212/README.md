# 2026-12-12 夹爪默认打开与舵机实测

本轮仅使用 ST-Link SWD，通过 Keil μVision 下载正式工程并在运行中读写调试变量。未打开 VCP，未下发底盘指令。以下读数手工转录自 Keil 调试窗口。

## 固件

- PB14 初始化和重新初始化均应用 GRIPPER_OPEN，PB15 保持 GIMBAL_UP。未改变原有脉宽、协议、通信、引脚、周期或 S288 参数。
- [Keil 全量编译](production_build.htm) 0 错误、0 警告。20:14:37 下载 TB6612.axf，显示 Erase Done、Programming Done、Verify OK。
- HEX SHA256 为 `e05c9f7f7fbe4d3a1fa748fca2072716b6bfbe42624eb7dea22231bd42a29354`。[本地 HEX 与 AXF 加载段一致](image_check.log)，HEX 长度 109208 字节。板端采用 Keil 下载校验，未额外独立逐字节读回。改前镜像、符号和源码见 before.zip。

## 运行中的 SWD 采样

| 阶段 | 夹爪 / 云台状态 | TIM12 CCR1 / CCR2（μs） |
|---|---|---|
| 启动后 | 应用脉宽 750 / 1150 | 750 / 1150 |
| 夹爪闭合 | 2 / 1 | 1400 / 1150 |
| 夹爪打开 | 1 / 1 | 750 / 1150 |
| 云台下俯 | 1 / 2 | 750 / 1900 |
| 云台上仰 | 1 / 1 | 750 / 1150 |

通过 g_gripper_request、g_gimbal_request 分别写 2、1。用户确认两路实际动作均正确。未用示波器量引脚波形，未单独断电冷启。

| S288 目标 | 相对 150° 的编码器反馈 | 温度（℃） | rx_ok |
|---|---:|---:|---:|
| 150° 启动 | −0.02° | 60 | 24148 |
| 150° 两路 PWM 测试后 | −0.02° | 61 | 57881 |
| 140° | −9.98° | 62 | 94897 |
| 160° | +9.98° | 63 | 104204 |
| 150° 返回 | −0.01° | 62 | 113147 |

通过本次 AXF 对应的 req_target_deg 写入小角度目标。各采样点 fb_valid=1、fb_mode=1、fault_latched=0，动作前后 crc_err、uart_err、fb_merror 均为 0。反馈反映舵机编码器，未测相机光轴。首末采样 TIM5 四路 CCR 全零、PE14=0、底盘故障为 0、STOP、树莓派离线。已退出调试。

## 软件检查

[工程集成通过，完整回归中断](host.log)。[舵机测试工具 10 项](servo_bench.log)、[配置与生成恢复 2 项](config.log)通过。[ArmClang 语法检查](syntax.log)覆盖舵机 3 组、树莓派链路 3 组、S288 1 组，未运行这些 C 测试二进制。命令行环境启动 GCC 和 armasm 遇到 WinError 623，自动构建退出 1，改由 Keil 桌面端完成重编、下载和 SWD 实测。旧 diagnostic_report.json 与本次无关。

## 20:25 编译错误修复

上轮调试时误粘到 main.c 第 82 行的调试表达式在保存后导致[编译失败](main_error_before_fix.log)。仅移除该表达式并重新载入源码。工程集成检查通过，Keil 全量重编 0 错误、0 警告，AXF 加载段与 HEX 全部 109208 字节相同，HEX SHA256 与上方实测版本一致。此次未重新烧录。
