# H743 ↔ 树莓派协议 v4 + S288 端到端验收记录（2026-11-28）

## 构建与固件身份

- 工程：`MDK-ARM/TB6612.uvprojx`（正式底盘固件，启用 `S288_ENABLE=1`，`USART2 / PD5` 6 Mbps 单线半双工驱动后置宇树 S288，停用原 `USART2` 115200 调试/VOFA/里程输出）。
- Keil 编译：`0 Error(s), 0 Warning(s)`（Code=108,276 B，RO=2,816 B，RW=1,360 B，ZI=23,236 B）。
- 烧录核对：逐字节核对 **111,192 字节** 一致；HEX SHA256：`7ea6a37dfd1a5f49aee617c6cced4e72c0b9afc64c47cd7a8211997f2bdc5627`。
- 主机回归：`tests/check_project.ps1`、`tests/test_rpi_protocol_v3.py`（9/9，含 v4 33 B 与 v3 21 B 兼容）、`tests/test_link_diagnosis.py`（5/5）、`rx_dma`（13 组含 PASS 13）、`serial_fallback`（18 组）、`dual_uart`、`protocol_v4`（11 组）、`rpi_link`（28 组含 PASS 28）、`rpi_actuators_disabled`（28 组）、`ascii_commands`（13 组）全部通过。

## 端到端 ST-Link VCP（PA9/PA10，921600/8N1）实测

- 自动检测串口：`STMicroelectronics STLink Virtual COM Port`（本轮端口 `COM3`，`VID:PID=0483:374B`）。
- 原始证据：[v4_s288_e2e_210321.json](v4_s288_e2e_210321.json) · 测试脚本：[run_v4_s288_e2e.py](run_v4_s288_e2e.py)。
- 通信汇总：下行 50 Hz 发送 **709 帧** `STOP + gimbal_deg`，MCU `g_rpi_accepted = 709`、`g_rpi_rejected = 0`、`g_rpi_unknown = 0`；PC 收到 **824 帧** 33 字节 v4 `0x11` 状态帧（`len = 0x1B`），**CRC 错误 0、长度错误 0**、`g_rpi_tx_dropped = 0`，`stamp_ms` 严格按 20 ms 单调递增，全程无 `0x7FFF` 未知帧。

| 阶段 | 下发 `gimbal_deg` | 收到 v4 帧数 | 末段均值 `servo_cdeg/100` | 稳态误差 | 末段峰峰值 | `stamp_ms` 范围 |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| `passive_boot` | — | 74 | 90.00° | — | 0.00° | 730..2190 |
| `cmd_90` | 90° | 60 | 90.00° | +0.00° | 0.00° | 2210..3390 |
| `cmd_60` | 60° | 100 | 60.03° | +0.03° | 0.00° | 3410..5390 |
| `cmd_120` | 120° | 125 | 119.81° | -0.19° | 0.00° | 5410..7890 |
| `cmd_30` | 30° | 150 | 30.04° | +0.04° | 0.00° | 7910..10890 |
| `cmd_150` | 150° | 150 | 149.81° | -0.19° | 0.00° | 10910..13890 |
| `cmd_return_90` | 90° | 125 | 90.02° | +0.02° | 0.00° | 13910..16390 |
| `watchdog_idle` | — | 40 | 90.02° | — | 0.00° | 16410..17190 |

## 板端读回与实时性核查

- **S288（`USART2 / PD5`，PLL2Q = 96 MHz，`BRR = 16`）**：`tx_count = 8,939`、`rx_ok = 8,939`（100%，500 Hz），`crc_err = 0`、`no_reply = 0`、`uart_err = 0`、`fb_merror = 0`、`fb_vol = 11.5 V`、`fb_temp = 59 ℃`（绕组 `43 ℃`）；看门狗触发 1 次后自动解锁（`fb_mode = 0`、`armed = 0`）。
- **电机与原 PWM 舵机**：四轮 `TIM5 CCR = [0, 0, 0, 0]`；三路 PWM 读回 `[1625, 1150, 1500] μs`（夹爪闭合、云台仰、PB11 中位）。
- **1 kHz 控制任务实时性**：`control_max_cycles = 1,592`（`3.98 µs`）、`latency_max_cycles = 1,270`（`3.18 µs`）；单独复核连续两次 SWD 挂接导致 `overruns` 由 `2 → 4`（SWD 挂接/断开副作用，与既有文档一致），17.8 s 运行期间无新增 overrun。

## 尚未验证边界

- 真实树莓派 ROS 2 融合节点接入实测；
- 96 MHz `PLL2Q` 下 `USART3 (115200)` 接实机 IMU（ATK-MS901M）的在线收帧验证（当前仅验证了 `BRR = 833` 重算）；
- S288 挂实际摄像头负载后的外部视觉角度标定与底盘同步移动工况。
