# S288 绝对 0° 上电自动归位与方案 A 抗饱和 PID 实机验收（2026-11-30）

## 固件身份与改动
- 工程：`MDK-ARM/TB6612.uvprojx`（Keil 编译 **0 Error, 0 Warning**）
- Flash 逐字节核对：**112,472 字节** 一致；HEX SHA256：`0014a4faa50b5ff61b71f879a474ede711ef5c41c2d3e41f40996835017122b1`
- 核心修改（[app_config.h](../../Core/Inc/app_config.h)、[s288_servo.h](../../Core/Inc/s288_servo.h)、[s288_servo.c](../../Core/Src/s288_servo.c)）：
  1. **绝对 0° 锚定 + 上电自动归位**：`S288_ABS_HOME_ENABLE=1`、`S288_HOME_RAD=0.0f`（对应逻辑 `90°`）、`S288_BOOT_AUTO_HOME=1`；经 `S288_WrapPi()` 走最短圆弧，避免跨 `0°/360°` 接缝绕远扯线。
  2. **方案 A 抗饱和 PID 保持**：S288 内环 MIT PD（`Kp=8.0, Kd=0.25`）+ STM32 500 Hz 外环力矩前馈积分（`S288_KI=12.0`、`S288_I_TOR_MAX=0.08 N·m`、积分分离门限 `3.0°`、静态死区 `0.03°`，仅用新鲜 `fb_pos` 积分；切目标/看门狗/故障自动清零）。
  3. **总线换向抢占修复**：发送 20 B 后先可中断等待 `TXFE`，再在 `<2 µs` 有界关中断保护下完成 `TC → 切开漏 + TE=0, RE=1`，消除 1 kHz `TIM6` 抢占导致的阶段性 `no_reply`。

## 实机 6 阶段验收结果
- 测试脚本：[verify_home_pid.py](verify_home_pid.py) · 原始证据：[verify_home_pid_192007.json](verify_home_pid_192007.json)
- 串口：自动检测 ST-Link VCP（`VID:PID=0483:374B`，本轮 `COM3`，`PA9/PA10` 921600/8N1），S288 接 `USART2 / PD5`。

| 阶段 | 场景 | 下发目标 | 末段均值 `servo_cdeg/100` | 稳态误差 | 保持峰峰值 | 板端读回摘要 |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| Phase 1 | 上电无树莓派帧自动归位 | — | `90.01°` | `+0.01°` | `0.00°` | `fb_pos=0.007°`, `fb_mode=1`, `rx_ok/tx=1226/1226` |
| Phase 2 | VCP 驱动至 `+60°` PID 保持 | `150°` | `149.99°` | `-0.01°` | `0.00°` | `fb_pos=59.9925°`, `rx_ok/tx=2786/2786` |
| Phase 2b | 停发后看门狗解锁（保持在 `+60°`） | — | — | — | — | `fb_pos=59.9923°`, `fb_mode=0`, `armed=0`, `int_tor=0` |
| Phase 3 | **`+60°` 位置复位 STM32，无树莓派帧自动回 `0°`** | — | `90.02°` | `+0.02°` | `0.00°` | 首帧 `148.48°` 平滑回位至 `fb_pos=0.0234°`, `fb_mode=1`, `int_tor=-0.01943 N·m`, `rx_ok/tx=1668/1668` |
| Phase 4 | VCP 驱动至 `-60°` PID 保持 | `30°` | `30.01°` | `+0.01°` | `0.00°` | `fb_pos=-59.9864°`, `rx_ok/tx=3300/3300` |
| Phase 5 | VCP 回 `0°` PID 保持 | `90°` | `90.016°` | `+0.016°` | `0.01°` | `fb_pos=0.0165°`, `rx_ok/tx=4927/4927` |
| Phase 6 | 停发后看门狗解锁与实时性核查 | — | `90.02°` | — | `0.00°` | `fb_mode=0`, `int_tor=0`, `ctrl_max=3.89 µs`, `lat_max=3.225 µs`, `TIM5 CCR=[0,0,0,0]`, `rx_ok/tx=5427/5428`, `crc_err=0`, `uart_err=0`, `merror=0` |

## 主机回归
- 新增 [test_s288_servo.c](../test_s288_servo.c)（`-Wall -Wextra -Werror`）：覆盖 `wrap_pi`、跨 `0°/360°` 接缝锚定、上电平滑归位、恒定外扰 `0.03 N·m` 下 PID 收敛至死区、死区防抖、过期反馈防积风、抗饱和限幅、切目标与解锁清零，全部通过。
- `test_rpi_link`（28/28）、`test_rpi_disabled`（28/28）、`check_project.ps1`、`test_rpi_protocol_v3.py`、`test_link_diagnosis.py` 全部通过。
- 待验证边界：S288 断电冷重启跨 `0°/360°` 接缝（如 `340°` 断电再上电）实物复测、挂实际摄像头偏心负载长时温升与外部视觉标定。
