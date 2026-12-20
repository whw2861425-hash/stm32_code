# 测试记录索引

更新于 2026-12-10。当前配置和复测顺序见[工程状态](../当前状态与下一步.md)。主机回归、板端读回和机构实测分列，历史结果对应各自固件和现场条件。

## 最新固件与板端记录

2026-12-10 新版连接板已烧录，拨码 1～4 独立 ON/OFF 实测通过，结束为 `0x0`。PE14 电磁铁控制及四轮 PWM 均保持零。见[板端记录](dip_latest_board_20261210/board_check.json)和[固件主机回归](dip_latest_board_20261210/firmware_host.log)。

### 11-06 新车头及轮位记录

11-06 新车头及轮位适配版的 HEX SHA256 为 `4bf561d6041c25afb856075a5ad56ea6434366fc51d72dc8e2dddcf31daabc7a`。A右前/B左前/C左后/D右后，Flash 与 AXF 逐字节核对 109504 字节。全量主机回归通过，PD5/PD6 保存了 50 条有效里程；上位机约 20.1 Hz 连续显示，板端停车自检通过。见[当轮报告](chassis_reorientation_20261106/README.md)和[匹配固件与符号](chassis_reorientation_20261106/firmware_4bf561d6.zip)。

此前同日旧轮位的 IMU 仅修正里程计版及其无有效 IMU 时的零速验证见[历史阶段](imu_odometry_only_20261106/README.md)。

里程上位机软件验证见 [mileage_monitor_20261106](mileage_monitor_20261106/README.md)。8 项新回归及现有里程解析器 10 项回归通过，实际收帧及原生界面显示已在新布局阶段验证。

### 11-03 板端记录

下表对应启用横移航向补偿的历史版本。其匹配固件与符号见 [firmware_39928a3d.zip](lateral_vcp_20261103/firmware_39928a3d.zip)。

| 项目 | 报告与原始证据 | 已验证范围 |
| --- | --- | --- |
| 大场地横移，拆除擦地物并理线后 | [报告](lateral_vcp_20261103/README.md)、[右 350](lateral_vcp_20261103/field_clear_right_350/capture.json)、[左 350](lateral_vcp_20261103/field_clear_left_350/capture.json) | 350 mm/s 双向各完成 2.85 s，IMU 最大绝对偏航 2.53°、3.10° |
| 450 mm/s 分向测试 | [右移](lateral_vcp_20261103/field_clear_right_450/capture.json)、[左移](lateral_vcp_20261103/field_clear_left_450/capture.json) | 右移完成 4 s，里程计估计 1.66 m。左移约 2.44 s 因 IMU 姿态超限停车。测试时开发板未固定到底盘，待固定后复测车体航向 |
| 候选版主机与 Keil | [主机回归](lateral_vcp_20261103/host_field_heading_elevated.log)、[Keil 日志](lateral_vcp_20261103/keil_field_heading_elevated.log) | 全量回归通过，含 RX DMA PASS 13，Keil 0 错误、0 警告 |
| 新连接板、低速横移和 VCP 双向通信 | [横移报告](lateral_vcp_20261103/README.md)、[低速补偿汇总](lateral_vcp_20261103/heading_final_summary.json) | 60、100 mm/s 横移修复前后对照、IMU +X 朝上安装核验、前后/旋转、舵机 PWM、断连停车。真实树莓派和外部平移轨迹待验收 |

## 11-02 及更早的阶段记录

11-02 RX 恢复修复版保存在 [firmware_3c6d6419.zip](communication_review_20261102/firmware_3c6d6419.zip)。当次独立复核记录 IOC 拨码检查失败和 PC 抓包零状态帧，后续 VCP 板端记录见上节。

| 项目 | 报告/原始证据 | 已验证范围 |
| --- | --- | --- |
| 11-02通信独立复核 | [复盘](../通信问题复盘_20261102.md)、[摘要](communication_review_20261102/validation_summary.json) | 通信分项通过；全工程集成未通过、端到端未验收；本轮未操作硬件 |
| 参数集中与架构整理 | [说明](../参数配置与架构说明.md)、[验证摘要](architecture_config_20261101/validation_summary.json) | 完整C主机回归、3项配置检查通过，Keil 0错误/0警告；ROM100376B、静态RAM24360B；未烧录 |
| USART1 ORE接收恢复及烧录 | [修复报告](../树莓派串口接收死锁修复_20261101.md)、[check2.json](pi_link_ping_20261101/check2.json) | 报告记录烧录成功、向量读回一致；PC侧110帧、CRC/长度错误0，NAV模式出现；真实Pi未复测 |
| 双舵机协议控制 | [报告](../舵机串口协议驱动测试_20261101.md)、[servo_both.json](pi_servo_20261101/servo_both.json) | 558帧、错误0，状态/输出脉宽/CCR匹配，轮PWM0；云台机械动作尚未确认 |
| 舵机引脚采样 | [pins2.json](pi_servo_20261101/pins2.json) | GPIO高电平占比统计，不能当作示波器波形或机械到位证明 |
| 11-01 引脚配置及编译 | [检查报告](../引脚配置与供电滤波检查_20261101.md)、[验证摘要](schematic_pin_config_20261101/validation_summary.json)、[Keil日志](schematic_pin_config_20261101/keil_final.log) | 当次完成主机回归及全部16种拨码组合，Keil 0错误/0警告；ROM100156B，静态RAM24360B；当次仅编译 |
| 接收修复主机验证 | [修复报告](../树莓派串口接收死锁修复_20261101.md)、[零散输出归档](../archive/整理前接续与分项记录_20261101.zip) | 报告记录全量回归退出0；归档中 `tests/uart_rx_dma_results.txt` 为12组通过。未找到该次独立的全量回归合并日志，不虚构新运行记录 |

`check.json`、`servo.json`、`pins.json`是同日早一轮记录，保留用于对照；使用上表明确列出的文件判断后续结果。所有串口号仅为当次记录，不固定复用。

## 最近软件变更的阶段证据

以下日期目录保留回归日志、编译日志、摘要和文件哈希。其HEX哈希属于当时版本；旧“未烧录”结论不会覆盖后续接收修复版的烧录记录。

| 阶段 | 证据 | 范围 |
| --- | --- | --- |
| 最新原理图与GPIO配置 | [schematic_pin_config_20261101](schematic_pin_config_20261101/validation_summary.json) | 4路拨码输入、PE8先置低再输出、原始读取接口、IOC及完整回归/只编译；供电滤波为建议，实物未验收 |
| 上电关闭/向上、取消固定速度限幅 | [boot_uncapped_20261101](boot_uncapped_20261101/validation_summary.json) | 完整主机回归和Keil编译；高目标机械速度未验收 |
| v2协议、代码夹爪状态 | [protocol_v2_20261101](protocol_v2_20261101/validation_summary.json) | 字节布局、坐标、状态及主机工具验证 |
| ATK-MS901M及零漂处理 | [ms901m_20261031](ms901m_20261031/validation_summary.json) | 主机算法/通信与编译；静止漂移改善未做实物量测 |
| 树莓派主控与资源精简 | [pi_primary_20261031](pi_primary_20261031/validation_summary.json) | 主机回归、资源和编译；早期390RPM边界已被后续变更移除 |
| DMA接收与2ms服务 | [response_optimization_20261031](response_optimization_20261031/validation_summary.json) | 主机测试及编译；实际延迟/CPU占用未测，ORE后续修复见上表 |
| 舵机状态宏首次实现 | [servo_state_config_20261031](servo_state_config_20261031/) | 历史宏配置和编译检查；当前脉宽以源码为准 |

## 历史实测与追溯

| 主题 | 入口 | 限制 |
| --- | --- | --- |
| 双舵机直接跳转 | [servo_direct_20261031](servo_direct_20261031/summary.json)、[报告](../双舵机直接跳转测试_20261031.md) | 无软件缓动；实际转速、角度未测 |
| 舵机归中、左右方向 | [servo_center_20261030](servo_center_20261030/center90.json)、[servo_direction_20261030](servo_direction_20261030/)、[报告](../舵机控制测试_20261030.md) | 用户确认当时角度增大向左；不代替当前云台未动问题的验收 |
| 树莓派链路短程移动 | [rpi_link_drive_20261029d](rpi_link_drive_20261029d/)、[报告](../底盘树莓派链路移动测试_20261029.md) | 当时前后移动通过；同名前三轮失败记录保留，编码器位移非外部真值 |
| 后续地面矩阵失败 | [ground_matrix_20261029](ground_matrix_20261029/)、[ground_matrix_20261029_retry](ground_matrix_20261029_retry/) | 独立测试条件下的失败不能被早一次通过覆盖 |
| 地面短程/旋转与串口检查 | [短程复测报告](../底盘短程移动复测通过_20261028.md)、[旋转报告](../底盘原地旋转测试_20261028.md)、[实时串口报告](../串口实时收发检查_20261028.md) | `ground_*_20261028*`、`uart_live_receive_20261028`、`wheel_direction_20261028`原始数据全部保留 |
| 数字舵机台架 | [digital_servo_20261028](digital_servo_20261028/summary.json)、[报告](../数字舵机实机测试_20261028.md) | 历史固件、历史接线与脉宽，不当作当前整体验收 |
| PI、方向与地面修正 | [分档报告](../四轮PI低中高速实测_20261018.md)、[方向修正](../地面方向修正与复测_20261018.md)、[原始测量](../data/README.md) | 保留架空/地面差别与原始曲线；低速精度、定位未完成验收 |
| 旧IMU/纯轮式与工程迁移 | `jy61p_*`、`wheel_only_*`、`rpi_serial_*`、`ioc_cleanup_*`、`third_servo_*`日期目录 | 仅供版本追溯，当前主动驱动为MS901M |

`MDK-ARM/diagnostic_report.json`是2026-10-28串口超时的历史诊断文件，仍由部分工具读取，保留路径；它不表示2026-11-01链路仍失败。`MDK-ARM/.autodebug/`历史也保留。

## 主机验证入口

在工程根目录执行配置集成检查（只读，不连接硬件）：

```powershell
& .\tests\check_project.ps1
```

需要重新回归固件逻辑时执行下列命令，需已配置GCC与Python；它会重建测试EXE和分项输出：

```powershell
& .\tests\run_tests.ps1
```

`fixtures/`、`rtos/`、`mock_*.h`、测试C/Python源码、`synthetic_csv_wire.txt`均为输入依赖，不能当作临时文件删除。实际驱动电机/舵机的 `tools/` 工具与主机回归分开，按对应报告选择；本次整理没有运行硬件工具。

## 11-01 历史归档

[清理清单](../archive/cleanup_manifest_20261101.json)记录逐文件原路径、大小和SHA256；[整理检查](cleanup_20261101/validation.json)记录归档校验、保留文件校验及集成检查结果。

删除范围为当前可重建测试EXE、Keil对象/依赖等中间文件、Python缓存，以及已完整归档的16份分项输出和1份旧工程备份。旧状态说明与README也保存在[整理前归档](../archive/整理前接续与分项记录_20261101.zip)。历史实机JSON/CSV、失败记录、测试输入、当前HEX/AXF/MAP与日志没有删除。后续测试应写新目录，避免覆盖已有证据。
