# S288 迁移至 PB13 / UART5 上板验收记录（2026-12-05）

## 固件身份与烧录核对

- 工程：`MDK-ARM/TB6612.uvprojx`（`S288_ENABLE=1`，S288 由 `USART2/PD5` 迁至 `UART5/PB13 (AF14)`，同时恢复 `USART2/PD5/PD6` 115200 调试/VOFA/里程/ASCII 链路并在 `PLL2Q = 96 MHz` 下同步重算 `USART2/USART3 BRR = 833`）。
- Keil 编译：`0 Error(s), 0 Warning(s)`。
- SWD 烧录与核对（ST-Link `002700543400000B56315933`）：逐字节核对 Flash **122,976 字节** 一致，HEX SHA256：`329d558ee9c4a73d28368f0146b56da006944acb1da927fc15dc53e915624773`。

## 实测证据

- 静态与寄存器回读：[pb13_boot_233825.json](pb13_boot_233825.json) · 脚本：[verify_pb13.py](verify_pb13.py)
- 动态往返与软复位自归位：[pb13_motion_233919.json](pb13_motion_233919.json) · 脚本：[verify_motion.py](verify_motion.py)

## 核验结果

| 检查项 | 实测读回 | 结论 |
| --- | --- | --- |
| `PB13` 引脚配置 | `MODER=2 (AF)`、`AF=14 (UART5)`、`OTYPER=1 (空闲OD)`、`OSPEEDR=3`、`PUPDR=1 (PU)`、`IDR=1` | 符合设计 |
| `RCC` 与串口 `BRR` | `USART28SEL=1 (PLL2Q=96 MHz)`，`UART5 BRR=16`，`USART2 BRR=833`，`USART3 BRR=833` | 软复位前后一致 |
| S288 500 Hz 通信（上电持续 ~53 s） | `26,735 / 26,735`（100%），`crc_err=0`、`no_reply=0`、`uart_err=0`、`fb_merror=0`、`fault_latched=0` | 通过 |
| 上电自动归位（`-90.00°`） | `servo_cdeg=-9002`（`-90.02°`，误差 `-0.019°`），`fb_mode=1`、`armed=1`、`boot_anchored=1` | 通过 |
| 动态小步进（`target_deg=20`，`-70.00°`） | `servo_cdeg=-7002`（`-70.02°`，误差 `-0.020°`），累计 `27,903 / 27,904`（SWD 挂接瞬态 1 帧无应答，`crc_err=0`、`uart_err=0`） | 通过 |
| `SYSRESETREQ` 软复位自归位 | 从 `-70.02°` 复位后自动回位至 `servo_cdeg=-8999`（`-89.99°`，误差 `+0.010°`），`1,453 / 1,453`（100%） | 通过 |
| `USART2` / `USART3` / `USART1` 共存 | `g_uart2_tx_frames=2,790`（50 Hz，0 错）、`g_rpi_tx_frames=264`（50 Hz，0 丢）、`g_imu_rx_bytes=619,558`（`g_imu_sample` 活跃非零 98 B） | 通过 |
| 安全与 RTOS 时序 | 四轮 `TIM5 CCR=[0,0,0,0]`，三路 PWM `[1125, 1150, 500] μs`，`control_max=4.143 μs`、`latency_max=4.390 μs`，栈余量 `ctrl=705 / comm=484 / svc=146` 字 | 通过 |

## 注意与未测边界

- 本次测试未打开 ST-Link VCP（`COM16`），未做 PC 经串口向 `USART1` 下发树莓派协议帧或在 `USART2` 外部抓取 115200 字节流的对端收包验收。
- 持续带载保持期间 `fb_temp` 读回 `63 → 70 → 69 ℃`（绕组 `45 ℃`，供电 `12.0 V`），接近固件保护阈值 `S288_MAX_TEMP_C = 70 ℃`（`> 70` 触发锁存），长时保持工况需关注温升。
