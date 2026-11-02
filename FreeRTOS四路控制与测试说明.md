# FreeRTOS四路控制与测试说明

最新结果与后续任务先读[当前状态与下一步](当前状态与下一步.md)。2026-10-18串口优化已烧录，144组固件、14项Python、15项架空实机验收项通过，AutoDebug退出码0。本文描述当前结构，旧版优化过程已放入[历史归档](archive/README.md)。

## 任务与中断

| 路径 | 周期/优先级 | 工作 |
|---|---|---|
| TIM6 ISR | 1ms，NVIC优先级5 | 采四路编码器，记录DWT周期，通知控制任务；漏完成或间隔超过1.5ms锁定时序故障 |
| control任务 | 通知驱动，任务优先级5 | 四路独立PI、斜坡、保护、输出与一致反馈快照 |
| serial任务 | 2ms，优先级2 | 非阻塞UART/DMA处理、50Hz JustFloat上传 |
| service任务 | 10ms，优先级1 | 最多128字节RX解析，统一调试/测试客户端、100Hz里程计、舵机和电压服务 |

CMSIS-RTOS2的`osKernelInitialize → MX_FREERTOS_Init → osKernelStart`为启动入口，应用任务静态分配。HAL使用TIM7时基，内核使用SysTick；SVC/PendSV由单一CM7移植层提供。CPU400MHz，AHB200MHz，APB100MHz，开启I/D Cache。

## 模块与参数

- `app_rtos.c`：任务、通知、采样时序与诊断；控制任务不能阻塞。
- `motor_driver.c`：对外接口、配置/目标邮箱、手动诊断；`motor_control.c`和`motor_pi.c`：四路控制状态；`motor_encoder.c`和`motor_output.c`：计数与硬件输出。
- `chassis_command.c`：V指令纯解析、X型运动学、累计编码器里程计；`chassis_serial.c`：跨块组帧、RPM/CLEAR、互斥和续期。
- `control_uart.c`：RX逐字节中断、256字节环形缓冲；TX DMA1 Stream0，AXI SRAM缓存对齐并清Cache。超时异步中止前不复用缓冲。
- `motor_telemetry.c`：41通道、50Hz；`mcu_support`：已安装故障追踪，故障路径先停输出。

轮序A左后/B右后/C右前/D左前。最新地面物理前向已确认：编码器符号−1/+1/+1/−1，输出符号+1/+1/−1/−1，两组必须配对。65mm轮径、22569计数/圈。当前轴距204mm、中心轮距226.4mm、旋转系数215.2mm，X型45°滚子假设。详见地面方向修正与复测报告。

Kp=700、Ki=370按10ms定义，1ms时积分增益37；斜坡780RPM/s，目标±390RPM，默认输出±1000‰。PI用最近最多5ms平均计数速度；显示滤波仅用于观察。里程计用64位累计计数差、double内部积分，停车滑行继续累计，没有外部航向或滑移补偿。

## 串口及保护

COM5，115200/8N1；V车体速度、R单轮/四轮RPM、STOP与停车CLEAR，CRC和CRLF见[串口说明](串口移动指令说明_20261008.md)。V/R每50～100ms发送，重复目标只续期，改变目标才提交。

500ms无有效更新或续期时锁定故障1并四轮停车；错误帧不能续期，恢复发送不能自动清故障。无反馈保护：活动轴当前/前次输出绝对值均≥200‰，经过启动/换向300ms宽限后，连续500ms无计数则四轮停止并锁定故障2。漏周期触发故障4。换向至少空白1ms。

STOP清目标和输出但保留故障；CLEAR仅在空闲、四轮目标/PWM均0且控制/滤波速度绝对值均≤3RPM时接受，清除后仍停车。串口和调试/开环诊断客户端互斥，串口运行时调试目标及续期不能接管。停止与清除丢弃当时积压请求，后续新指令才可启动。

## Keil入口与诊断

通常直接串口控制。原调试入口保留：`g_tuning_mode=0`、channel=0～3单轮/4四轮、`g_tuning_rpm`，最后递增`g_tuning_request_seq`。运行中同通道RPM可更新，0停车；从首次启动起5秒全停，不因调速延长。mode=1为原手动车体五秒测试；切换调试模式/通道先停车。`g_test_request=1`为逐轮开环正反诊断，与闭环互斥。运动时不要暂停CPU。

`g_motor_feedback`为四轮快照；代码使用`Motor_GetFeedback`一致读取，状态查询使用16字节`Motor_GetStatus`，查询不续期。`g_rtos_stats.overruns`必须为0；`control_max_cycles`及`latency_max_cycles`除以400得到微秒。栈水位首次及每1000ms采样，字数乘4为字节，不能把静态栈估计当实际余量。上轮overruns=0、HAL/RTOS时基1002.3/1004.3Hz。

## 重新验证

软件运行`tests/run_tests.ps1`；Python工具共14项。新增行为由命令/RTOS专项覆盖，605338次原路径逐位控制对照通过。需要上板时使用stm32-autodebug技能与`tools/autodebug_serial_test.py`，完整闭环仅退出0算完成；原始证据和HEX见[最新验收报告](串口控制优化与验收_20261018.md)。

清理后保留测试源码、夹具、工程配置、库、最新AXF/HEX/MAP/构建报告及AutoDebug历史；对象文件和EXE可重新生成。本次文件整理没有重新运行电机。架空测试不证明带载、高转速、地面轨迹或厘米级定位。
