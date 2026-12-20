# S288 树莓派控制卡死问题复现、根因与修复验收（2026-12-06）

## 问题现象与复现证据

- **现场只读捕获**：上电运行的板端出现 `UART5` 500 Hz 通信正常、`fb_merror = 0`、`fb_temp = 62 ℃`、`req_armed = 1`，但 **`fault_latched = 1`、`armed = 0`、`fb_mode = 0`**，下发新目标 `170°` 完全不动作。
- **复现过程**（[repro_freeze_185814.json](repro_freeze_185814.json) · [repro_freeze.py](repro_freeze.py)）：软复位后连续周期切角（`150° → 120° → 180° → 150°`），运行至 **`t = 72.6 s`** 时 `fb_temp` 刚越过 `70 ℃`（绕组 `fb_sensor` 仅 `47 ℃`，`fb_merror = 0`，通信 `37,695/37,696`），立即置位 `fault_latched = 1` 并在半程 `-24.31°` 断力矩停住；随后温度回落到 `69 ℃` 并下发新目标 `130°`，依然永久维持 `fault_latched = 1, fb_mode = 0` 无法恢复。

## 根因分析

1. **软件过温阈值过低**：原 `S288_MAX_TEMP_C = 70 ℃`，远低于宇树 S288 官方保护规格（驱动板保护 `90 ℃`、绕组保护 `120 ℃`）；而 S288 常规连续闭环控角时热平衡温度即在 **`68～72 ℃`**，运行数十秒便会越过 `70 ℃` 触发误锁存。
2. **故障锁存无自动恢复路径**：原 `s288_servo.c` 一旦 `fault_latched = 1`，没有任何清零机制，即使温度回落或瞬态 `MError` 消失也永久“卡死”直到复位 STM32。
3. **启动归位超时与临界区隐患**：原 `boot_homing` 超时（4 s）同样置位永久 `fault_latched = 1`；`S288_SetTargetDeg()` 写入 `req_target_deg`/`req_disarm`/`req_armed` 时未加临界区保护。

## 修复内容

- [app_config.h](../../Core/Inc/app_config.h)：`S288_MAX_TEMP_C = 82`、`S288_RECOVER_TEMP_C = 75`、`S288_FAULT_RECOVER_MS = 500U`、`S288_BOOT_HOME_TIMEOUT_MS = 6000U`。
- [s288_servo.h](../../Core/Inc/s288_servo.h) / [s288_servo.c](../../Core/Src/s288_servo.c)：
  - 新增 `S288_UpdateFaultState()`：过温需连续 5 帧（10 ms）超过 `82 ℃` 防单点毛刺，`MError != 0` 立即安全断力矩；满足 `MError == 0 && Temp <= 75 ℃` 连续 `500 ms` 后自动解除 `fault_latched` 并从当前实际位置平滑重锚恢复跟踪（持续硬件故障仍保持安全断开）；
  - `boot_homing` 超时后记录 `S288_FAULT_BOOT_TIMEOUT` 原因位并平滑交出控制权，不再永久锁死；
  - 新增 `g_s288_status.fault_reason` 故障原因位；`S288_SetTargetDeg()` 使用临界区原子写入。
- [test_s288_servo.c](../test_s288_servo.c)：新增 7 项热滞回、去抖、冷却恢复与瞬态/持续 `MError` 单元测试（29/29 通过）。

## 修复后实机验收

- **固件身份**：Keil 0 错误、0 警告；SWD 逐字节核对 Flash **123,200 字节**，HEX SHA256：`bb88263a48f25cae4614dd5390c74fcb61325b037ac3b81f1e581c9103272863`。
- **证据**：[verify_fix_190304.json](verify_fix_190304.json) · [verify_fix.py](verify_fix.py)
- **115 s 持续多角度循环（`150° → 120° → 180° → 260° → 150°`）**：温度自然平衡在 **`72 ℃`**（绕组 `48 ℃`），全程 **`any_fault_samples = 0`**、`fault_reason = 0`、`fb_merror = 0`，累计 **`63,111 / 63,113`（99.997%）**、`crc_err = 0`、`uart_err = 0`，稳态定位误差 `≤0.05°`。
- **故障锁存自动恢复实测**：在 `72 ℃` 下经 SWD 注入 `fault_latched = 1 (OVERTEMP)` 后立即安全断力矩（`fb_mode = 0`），500 ms 后自动解除锁存并平滑到位 `180° (+30.05°)` 与回 `150° (+0.02°)`；四轮 `TIM5 CCR = [0, 0, 0, 0]`，结束已卸力。
