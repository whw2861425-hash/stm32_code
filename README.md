# 工创赛 STM32机器人固件（gongchuang-robot-stm32）

工程包含四轮闭环控制、树莓派 v3 串口接口、PB14 夹爪（PTK7462，333 Hz）、PB10 垂直云台（50 Hz）、PB11 旋臂（PM25S）和 ATK-MS901M 里程计融合。Keil 工程见 [TB6612.uvprojx](MDK-ARM/TB6612.uvprojx)。

先读[当前状态与下一步](当前状态与下一步.md)，再按[测试记录索引](tests/README.md)查看证据。2026-12-10 连接板的拨码输入为 PB2、PE8、PE10、PE12，闭合接地。PE14 为电磁铁控制，默认输出低。

2026-11-02 的 RX 恢复修复与当时的测试边界见[通信问题复盘](通信问题复盘_20261102.md)。项目备份名称为 `gongchuang-robot-stm32`。

## 使用入口

应用参数统一在 [app_config.h](Core/Inc/app_config.h)，包括 PI、编码器/里程计、舵机脉宽、IMU 融合、保护、通信和调度。调参和模块职责见[参数配置与架构说明](参数配置与架构说明.md)。

| 任务 | 入口 |
| --- | --- |
| 树莓派接线与字节协议 | [树莓派串口协议](树莓派串口协议.md)：USART1 PA9/PA10，921600/8N1 |
| 夹爪开闭、云台俯仰、旋臂升降 | [调试说明](夹爪与云台调试说明.md)；六项脉宽集中在 [app_config.h](Core/Inc/app_config.h) |
| IMU接线与零漂调参 | [ATK-MS901M说明](ATK_MS901M零漂优化说明.md)；参数在 [app_config.h](Core/Inc/app_config.h) |
| 电机接线与轮位 | [四路驱动接线](四路驱动接线.md)；最新极性以当前状态及源码为准 |
| 连接板、拨码和电磁铁 | [2026-12-10 接线与电平](引脚配置与供电滤波检查_20261101.md#2026-12-10-当前连接板)。`GPIO_ReadDipSwitches()` 以 ON 为逻辑 1。 |
| 主机回归 | [tests/run_tests.ps1](tests/run_tests.ps1)；运行方式见测试索引 |
| 最新固件与符号 | [HEX](MDK-ARM/TB6612/TB6612.hex)；匹配HEX/AXF/MAP在[固件包](tests/communication_review_20261102/firmware_3c6d6419.zip)，解压后使用 |
| 历史追溯与清理 | [archive/README.md](archive/README.md) |

## 目录

- `Core/`：应用源码及配置；`Drivers/`、`Libs/`、`mcu_support/`：驱动与运行支持。
- `MDK-ARM/`、`TB6612.ioc`：Keil工程、CubeMX配置及当前构建产物。
- `tools/`：主机测试、串口与调试工具；部分工具会操作硬件，执行前按相应说明确认测试范围。
- `tests/`：主机测试源码/夹具及按日期保存的验证证据；`data/`：原始测量与分析。
- `analysis/`：电路检查资料；`archive/`：历史快照和清理清单。

2026-11-01较早的资料整理仅更新说明、归档零散记录并删除可重建文件；随后按用户要求完成了上文的应用重构。本轮没有操作硬件。完整历史数据、失败记录、源码及当前固件保留。

用户已授权公开协作：[GitHub仓库](https://github.com/whw2861425-hash/-)。克隆、分支调试及离线恢复方式见[协作与备份说明](GitHub备份说明.md)；上传以远端提交哈希核对结果为准。
